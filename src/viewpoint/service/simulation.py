"""Manage the simulation worker, rendering, playback and telemetry."""

import logging
import math
import queue
import threading
from datetime import datetime
from pathlib import Path
from time import monotonic

import numpy as np
from PIL import Image

from viewpoint.acquisition.real_capture import RealCapture
from viewpoint.acquisition.real_run import RealRunner
from viewpoint.robot.telemetry import LiveTwin, RoboFlowTelemetry
from viewpoint.simulation.config import load_config
from viewpoint.simulation.planner import run
from viewpoint.simulation.replay import replay
from viewpoint.simulation.web_image import jpeg
from viewpoint.simulation.web_scene import set_camera_preset, update_scene
from viewpoint.simulation.world import World

logger = logging.getLogger(__name__)


class Cancelled(KeyboardInterrupt):
    pass


class Simulation:
    """Own all MuJoCo and OpenGL objects on one worker thread."""

    def __init__(self, config, speed):
        self.config = load_config(config)
        self.speed = speed
        self.lock = threading.Lock()
        self.jobs = queue.Queue(maxsize=1)
        self.cancel = threading.Event()
        self.shutdown = threading.Event()
        self.ready = threading.Event()
        self.pending_camera = None
        self.state = {
            "status": "Starting",
            "busy": False,
            "result": None,
            "view": None,
            "joints_deg": [],
            "flange_mm": [],
        }
        self.scene_image = None
        self.camera_image = None
        self.renderer = None
        self.last_render = 0.0
        self.startup_error = None
        self.real = None
        self.thread = threading.Thread(target=self._worker, name="simulation", daemon=True)
        self.thread.start()
        if not self.ready.wait(30):
            self.shutdown.set()
            raise RuntimeError("Timed out starting the simulation renderer")
        if self.startup_error is not None:
            raise RuntimeError(f"Unable to start simulation renderer: {self.startup_error}") from self.startup_error

    def snapshot(self):
        with self.lock:
            return dict(self.state)

    def image(self, name):
        with self.lock:
            return self.scene_image if name == "scene" else self.camera_image

    def start(self, action, real=False):
        with self.lock:
            if not self.thread.is_alive():
                raise ValueError("Simulation worker is not running")
            if self.state["busy"]:
                raise ValueError("A simulation job is already running")
            if action == "replay" and self.state["result"] is None:
                raise ValueError("Capture a simulation before replaying")
            if real and self.real is None:
                raise ValueError("Real acquisition needs the server started with --pi-ssh and a robot host")
            self.cancel.clear()
            self.state.update(busy=True, status=f"Starting {action}", view=None)
            self.jobs.put_nowait((action, real))

    def stop(self):
        with self.lock:
            if not self.state["busy"]:
                raise ValueError("No simulation job is running")
            self.state["status"] = "Stopping"
            self.cancel.set()

    def move_camera(self, action, dx, dy):
        if action not in ("rotate", "pan", "zoom", "home", "top", "front"):
            raise ValueError("Unknown camera action")
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 1
            for v in (dx, dy)
        ):
            raise ValueError("Camera deltas must be finite values between -1 and 1")
        with self.lock:
            pending = self.pending_camera
            if pending is not None and pending[0] == action and action in ("rotate", "pan", "zoom"):
                dx += pending[1]
                dy += pending[2]
            self.pending_camera = (action, dx, dy)

    def attach(self, world):
        import mujoco

        self.close_renderer()
        self.world = world
        self.cam = mujoco.MjvCamera()
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[3:] = 0
        self.opt.geomgroup[4] = 1
        self.initial_camera = True
        self.renderer = mujoco.Renderer(world.model, width=700, height=700)
        self.last_render = 0.0
        return self

    def is_running(self):
        return self.renderer is not None and not self.shutdown.is_set()

    def _camera_update(self):
        import mujoco

        with self.lock:
            movement, self.pending_camera = self.pending_camera, None
        if movement is not None:
            action, dx, dy = movement
            if action in ("home", "top", "front"):
                set_camera_preset(self.cam, action)
            else:
                kind = {
                    "rotate": mujoco.mjtMouse.mjMOUSE_ROTATE_V,
                    "pan": mujoco.mjtMouse.mjMOUSE_MOVE_V,
                    "zoom": mujoco.mjtMouse.mjMOUSE_ZOOM,
                }[action]
                mujoco.mjv_moveCamera(self.world.model, kind, dx, dy, self.renderer.scene, self.cam)
            return True
        return False

    def sync(self, *, force=False):
        if self.initial_camera:
            set_camera_preset(self.cam, "home")
            self.initial_camera = False
        changed = self._camera_update()
        now = monotonic()
        if not force and not changed and now - self.last_render < 0.1:
            return
        update_scene(self.renderer, self.world, self.cam, self.opt)
        image = jpeg(self.renderer.render())
        flange = self.world.flange_pose()
        with self.lock:
            self.scene_image = image
            self.state["joints_deg"] = np.round(np.degrees(self.world.q), 2).tolist()
            self.state["flange_mm"] = np.round(flange[:3, 3] * 1000, 2).tolist()
        self.last_render = now

    def poll(self):
        if self.cancel.is_set() or self.shutdown.is_set():
            raise Cancelled()
        if self._camera_update():
            self.sync(force=True)

    def close_renderer(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def close(self):
        self.shutdown.set()
        self.cancel.set()
        self.thread.join(timeout=10)
        if self.thread.is_alive():
            logger.warning("Simulation worker did not stop within 10 seconds")

    def _preview(self, view_id, image):
        encoded = jpeg(image)
        with self.lock:
            self.camera_image = encoded
            self.state["view"] = view_id
            self.state["status"] = f"View {view_id}"

    def _worker(self):
        try:
            with World(self.config, gui=True, speed=self.speed, viewer_factory=self.attach) as world:
                world.frame_hook = self.poll
                self.sync(force=True)
                with self.lock:
                    self.state["status"] = "Ready"
                self.ready.set()
                while not self.shutdown.is_set():
                    try:
                        action, real = self.jobs.get(timeout=0.03)
                    except queue.Empty:
                        if self._camera_update():
                            self.sync(force=True)
                        continue
                    try:
                        if action == "capture":
                            folder = Path("outputs") / datetime.now().strftime("web_%Y%m%d_%H%M%S_%f")
                            with self.lock:
                                self.camera_image = None
                                self.state["status"] = "Capturing"
                            interleaved = bool(real and self.real is not None)
                            if real and self.real is None:
                                raise ValueError("Real acquisition is not configured")
                            if interleaved:
                                sampling = self.config["sampling"]
                                total = int(sampling["target_per_height"]) * len(sampling["heights_above_tray_m"])
                                self.real.begin(folder, total)
                                with self.lock:
                                    self.state["status"] = "Planning and executing point by point"
                            try:
                                summary = run(
                                    world,
                                    folder,
                                    poll=self.poll,
                                    on_capture=lambda record, rgb: self._preview(record["id"], rgb),
                                    after_view=self.real.execute_view if interleaved else None,
                                )
                            except Exception:
                                if interleaved:
                                    try:
                                        self.real.source.command("task_stop()")
                                    except Exception:
                                        logger.exception("task_stop after a failed real run also failed")
                                    self.real.state.update(busy=False, status="failed")
                                raise
                            if interleaved:
                                self.real.finish()
                            with self.lock:
                                self.state["result"] = str(folder)
                                self.state["status"] = (
                                    f"Capture {'complete' if summary['complete'] else 'below target'}: "
                                    f"{summary['accepted_total']} views"
                                )
                            if interleaved:
                                with self.lock:
                                    self.state["status"] = f"Real acquisition complete: {self.real.state['done']} views"
                        else:
                            folder = Path(self.snapshot()["result"])
                            with self.lock:
                                self.state["status"] = "Replaying"

                            def show(view, folder=folder):
                                with Image.open(folder / view["id"] / "rgb.png") as image:
                                    self._preview(view["id"], np.asarray(image.convert("RGB")))

                            replay(
                                folder,
                                gui=True,
                                speed=self.speed,
                                controls=False,
                                poll=self.poll,
                                on_view=show,
                                hold_open=False,
                                viewer_factory=self.attach,
                            )
                            with self.lock:
                                self.state["status"] = "Replay complete"
                    except Cancelled:
                        with self.lock:
                            self.state["status"] = "Stopped"
                    except Exception as error:
                        logger.exception("Simulation %s failed", action)
                        with self.lock:
                            self.state["status"] = f"Failed: {error}"
                    finally:
                        if self.world is not world:
                            self.attach(world)
                        self.sync(force=True)
                        with self.lock:
                            self.state["busy"] = False
                        self.jobs.task_done()
        except Exception as error:
            logger.exception("Simulation worker failed")
            if not self.ready.is_set():
                self.startup_error = error
                self.ready.set()
            else:
                with self.lock:
                    self.state.update(status=f"Simulation worker failed: {error}", busy=False)
        finally:
            self.close_renderer()


__all__ = [
    "LiveTwin",
    "RealCapture",
    "RealRunner",
    "RoboFlowTelemetry",
    "Simulation",
    "World",
    "load_config",
    "replay",
    "run",
]
