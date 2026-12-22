"""Read-only robot telemetry and a separate MuJoCo feedback view."""

from __future__ import annotations

import json
import logging
import math
import socket
import threading
from time import monotonic, time
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from viewpoint.core.types import Record

logger = logging.getLogger(__name__)

READ_COMMANDS = ("state_check", "check_running", "get_angles", "get_coords")


class RobotTelemetryError(RuntimeError):
    """The controller did not return a usable read-only sample."""


class RobotDisabledError(RobotTelemetryError):
    """The controller answered, but its joint feedback is not trustworthy."""


class TelemetryProtocolError(RobotTelemetryError):
    """The controller closed the link or answered out of sequence."""


def retry_delay(interval: float, failures: int, cap: float = 30.0) -> float:
    """Exponential backoff for a failed read, capped and never below ``interval``."""
    return min(cap, interval * 2 ** min(max(0, failures), 16))


class RoboFlowTelemetry:
    """Read-only RoboFlow adapter over one persistent TCP connection.

    Opening a fresh connection for every sample made the controller crash with a
    SIGSEGV in ``robot::SocketParser::OnRecvData`` after a few minutes of polling.
    The vendor ``pymycobot`` client keeps a single socket for the whole session,
    so this adapter connects once, reuses the socket for every sample and
    reconnects only after a failure.
    """

    def __init__(self, host: str | list[str], port: int = 5001, timeout: float = 2.0) -> None:
        if isinstance(host, str):
            host = [part.strip() for part in host.split(",")]
        self.hosts = [part for part in host if part]
        if not self.hosts:
            raise ValueError("At least one RoboFlow host is required")
        self.host, self.port, self.timeout = self.hosts[0], port, timeout
        self._socket: socket.socket | None = None
        self._lock = threading.Lock()
        self.connections = 0

    def _connect(self) -> None:
        errors = []
        for candidate in [self.host] + [name for name in self.hosts if name != self.host]:
            try:
                self._socket = socket.create_connection((candidate, self.port), timeout=self.timeout)
                self._socket.settimeout(self.timeout)
                self.host = candidate
                self.connections += 1
                return
            except OSError as error:
                errors.append(f"{candidate}: {error}")
        raise OSError("No RoboFlow host reachable (" + "; ".join(errors) + ")")

    def close(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            finally:
                self._socket = None

    def _exchange(self, name: str) -> int | list[float]:
        if self._socket is None:
            raise TelemetryProtocolError("Robot connection is closed")
        self._socket.sendall((name + "()\n").encode("ascii"))
        prefix = (name + ":").encode("ascii")
        reply = b""
        while len(reply) <= 4096:
            chunk = self._socket.recv(4096 - len(reply) + 1)
            if not chunk:
                raise TelemetryProtocolError(f"Incomplete RoboFlow response for {name}")
            reply += chunk
            if not (prefix.startswith(reply) or reply.startswith(prefix)):
                raise TelemetryProtocolError(f"Unexpected RoboFlow response for {name}")
            payload = reply[len(prefix) :].strip()
            if reply.startswith(prefix) and (
                payload.endswith(b"]") if name in ("get_angles", "get_coords") else payload in (b"0", b"1")
            ):
                value: int | list[float] = json.loads(payload)
                return value
        raise TelemetryProtocolError(f"Oversized RoboFlow response for {name}")

    def read(self) -> Record:
        with self._lock:
            return self._read_locked()

    def _read_locked(self) -> Record:
        if self._socket is None:
            self._connect()
        try:
            values = {name: self._exchange(name) for name in READ_COMMANDS}
        except (OSError, TelemetryProtocolError, json.JSONDecodeError):
            self.close()
            raise
        try:
            return self._validate(values)
        except RobotDisabledError:
            raise
        except ValueError:
            self.close()
            raise

    def command(self, text: str) -> str:
        """Send one motion command on the same socket and require an ``[ok]`` reply.

        The lock serialises commands with the read loop, so a polling read can
        never consume a command reply. The caller is responsible for the safety
        pre-checks; this adapter only reports protocol failures.
        """
        if not text.endswith("\n"):
            text += "\n"
        with self._lock:
            if self._socket is None:
                self._connect()
            try:
                if self._socket is None:
                    raise TelemetryProtocolError("Robot connection is closed")
                self._socket.sendall(text.encode("ascii"))
                reply = b""
                while len(reply) <= 4096:
                    chunk = self._socket.recv(4096 - len(reply) + 1)
                    if not chunk:
                        raise TelemetryProtocolError("Controller closed the link during a command")
                    reply += chunk
                    if reply.endswith(b"[ok]"):
                        return reply.decode("ascii", "replace").strip()
                    if reply.endswith(b"[error]") or reply.endswith(b"[fail]"):
                        raise TelemetryProtocolError(reply.decode("ascii", "replace").strip())
                raise TelemetryProtocolError("Oversized command reply")
            except OSError as error:
                self.close()
                raise TelemetryProtocolError(f"Command failed: {error}") from error

    @staticmethod
    def _validate(values: Record) -> Record:
        enabled, moving, angles, coords = (values[name] for name in READ_COMMANDS)
        if type(enabled) is not int or enabled not in (0, 1):
            raise ValueError("Invalid RoboFlow enabled state")
        if type(moving) is not int or moving not in (0, 1):
            raise ValueError("Invalid RoboFlow motion state")
        if (
            not isinstance(angles, list)
            or len(angles) != 6
            or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 360
                for v in angles
            )
        ):
            raise ValueError("Invalid RoboFlow joint feedback")
        if (
            not isinstance(coords, list)
            or len(coords) != 6
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in coords)
        ):
            raise ValueError("Invalid RoboFlow TCP feedback")
        if not enabled:
            raise RobotDisabledError("Robot is disabled; joint feedback is not reliable")
        return {"joints_deg": angles, "tcp_pose": coords, "enabled": True, "moving": bool(moving)}


class LiveTwin:
    """Poll a telemetry adapter; render raw joint feedback without robot control."""

    def __init__(
        self,
        config: Record,
        source: RoboFlowTelemetry | None = None,
        interval: float = 1.0,
        stale_after: float = 3.0,
        max_backoff: float = 30.0,
    ) -> None:
        self.config, self.source = config, source
        self.interval, self.stale_after = interval, stale_after
        self.max_backoff = max_backoff
        mapping = ((config or {}).get("robot") or {}).get("joint_mapping") or {}
        self.signs = np.asarray(mapping.get("signs", [1.0] * 6), dtype=np.float64)
        self.offsets = np.asarray(mapping.get("offsets_deg", [0.0] * 6), dtype=np.float64)
        self.mapping_status = "verified" if mapping.get("verified") is True else "unverified"
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.camera_event = threading.Event()
        self.state: Record = {
            "status": "offline" if source is None else "connecting",
            "message": "No robot configured" if source is None else "Waiting for feedback",
            "joints_deg": None,
            "tcp_pose": None,
            "enabled": None,
            "moving": None,
            "received_unix_s": None,
            "mapping": self.mapping_status,
            "source": "roboflow" if source is not None else "none",
        }
        self.last_received: float | None = None
        self.frame: bytes | None = None
        self.pending_camera: tuple[str, float, float] | None = None
        self.thread = None
        if source is not None:
            self.thread = threading.Thread(target=self._worker, name="live-twin", daemon=True)
            self.thread.start()

    def snapshot(self) -> Record:
        with self.lock:
            state = dict(self.state)
            age = None if self.last_received is None else monotonic() - self.last_received
        state["age_s"] = None if age is None else round(age, 2)
        if state["status"] == "live" and age is not None and age > self.stale_after:
            state["status"] = "stale"
            state["message"] = "Feedback timed out; displayed pose is frozen"
        return state

    def image(self) -> bytes | None:
        with self.lock:
            return self.frame

    def move_camera(self, action: str, dx: float, dy: float) -> None:
        if action not in ("rotate", "pan", "zoom", "home", "top", "front"):
            raise ValueError("Unknown camera action")
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 1
            for v in (dx, dy)
        ):
            raise ValueError("Camera deltas must be finite values between -1 and 1")
        if self.thread is None:
            raise ValueError("Live telemetry is not configured")
        with self.lock:
            pending = self.pending_camera
            if pending is not None and pending[0] == action and action in ("rotate", "pan", "zoom"):
                dx += pending[1]
                dy += pending[2]
            self.pending_camera = (action, dx, dy)
        self.camera_event.set()

    def close(self) -> None:
        self.stop_event.set()
        self.camera_event.set()
        if self.thread is not None:
            self.thread.join(timeout=8)
            if self.thread.is_alive():
                logger.warning("Live telemetry worker did not stop in time")
        if self.source is not None and hasattr(self.source, "close"):
            self.source.close()

    def _worker(self) -> None:
        if self.source is None:
            return
        import mujoco

        from viewpoint.simulation.web_image import jpeg
        from viewpoint.simulation.web_scene import set_camera_preset, update_scene
        from viewpoint.simulation.world import World

        try:
            with World(self.config) as world:
                camera = mujoco.MjvCamera()
                set_camera_preset(camera, "home")
                option = mujoco.MjvOption()
                option.geomgroup[3:] = 0
                option.geomgroup[4] = 1
                with mujoco.Renderer(world.model, width=700, height=700) as renderer:
                    next_read = 0.0
                    failures = 0
                    has_sample = False
                    while not self.stop_event.is_set():
                        sample = None
                        if monotonic() >= next_read:
                            try:
                                sample = self.source.read()
                                world.set_q(np.radians(self.signs * np.asarray(sample["joints_deg"]) + self.offsets))
                                has_sample = True
                                failures = 0
                                delay = self.interval
                            except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as error:
                                failures += 1
                                delay = retry_delay(self.interval, failures, self.max_backoff)
                                logger.warning(
                                    "Robot telemetry unavailable (%d): %s; retry in %.1fs", failures, error, delay
                                )
                                with self.lock:
                                    self.state.update(
                                        status="offline",
                                        message=f"{error} · retry in {delay:.0f}s",
                                        enabled=None,
                                        moving=None,
                                    )
                            next_read = monotonic() + delay
                        self.camera_event.clear()
                        with self.lock:
                            movement, self.pending_camera = self.pending_camera, None
                        if has_sample and (sample is not None or movement is not None):
                            update_scene(renderer, world, camera, option)
                            if movement is not None:
                                action, dx, dy = movement
                                if action in ("home", "top", "front"):
                                    set_camera_preset(camera, action)
                                else:
                                    kind = {
                                        "rotate": mujoco.mjtMouse.mjMOUSE_ROTATE_V,
                                        "pan": mujoco.mjtMouse.mjMOUSE_MOVE_V,
                                        "zoom": mujoco.mjtMouse.mjMOUSE_ZOOM,
                                    }[action]
                                    mujoco.mjv_moveCamera(world.model, kind, dx, dy, renderer.scene, camera)
                                update_scene(renderer, world, camera, option)
                            frame = jpeg(renderer.render())
                            with self.lock:
                                if sample is not None:
                                    self.state.update(
                                        sample,
                                        status="live",
                                        message="Read-only joint feedback",
                                        received_unix_s=time(),
                                    )
                                    self.last_received = monotonic()
                                self.frame = frame
                        self.camera_event.wait(max(0.0, next_read - monotonic()))
        except Exception as error:
            logger.exception("Live twin worker failed")
            with self.lock:
                self.state.update(status="error", message=f"Live twin failed: {error}", enabled=None, moving=None)
