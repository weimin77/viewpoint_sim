"""One-click serial real acquisition: plan, execute every point, capture.

The runner shares the controller connection with the read-only telemetry loop,
so the controller still sees a single client. Each station follows the strict
handshake: enabled and idle, joint margin, ``set_angles``, then wait until the
controller reports idle and the joints stay within tolerance for a hold window.

It is driven by the web worker: the worker plans the views in the simulation
world, then hands them over with the world so the runner can re-solve the joint
branch near the current pose.
"""

from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import subprocess
from time import monotonic, sleep

import numpy as np

logger = logging.getLogger(__name__)

REMOTE_DIR = "~/realsense_ws/data/handeye_fk"


class RealRunError(RuntimeError):
    """A station or capture step failed; the caller must stop the robot."""


def execution_plan(world, views, q_start, config):
    """Re-solve each view near the current pose, then order by travel distance.

    The planner's own IK branch can be far from the robot's current pose (up to
    180 deg on J3), which is not something to send in one hop. Re-solving the
    same camera pose with the current joints as seed keeps the motion small.
    """
    rng = np.random.default_rng(17)
    solved = []
    for view in views:
        target = np.asarray(view["T_BF_target"], dtype=float)
        best = None
        for q, _ in world.kin.solve(target, np.radians(q_start), rng, config["robot"]):
            if world.collision(q):
                continue
            distance = float(np.max(np.abs(np.degrees(q - np.radians(q_start)))))
            if best is None or distance < best[0]:
                best = (distance, q)
        if best is None:
            logger.info("View %s skipped: no collision-free solution near the current pose", view["id"])
            continue
        solved.append({"id": view["id"], "q_sim_deg": np.degrees(best[1]),
                       "height_above_tray_m": view.get("height_above_tray_m"),
                       "T_BC_target": view.get("T_BC_target")})

    ordered = []
    here = np.asarray(q_start, dtype=float)
    remaining = solved[:]
    while remaining:
        distance = [float(np.max(np.abs(item["q_sim_deg"] - here))) for item in remaining]
        index = int(np.argmin(distance))
        item = remaining.pop(index)
        ordered.append(item)
        here = item["q_sim_deg"]
    return ordered


class RealRunner:
    def __init__(self, config, telemetry, ssh, grab_script, output_root="outputs", *,
                 speed=200, tolerance_deg=0.1, hold_s=0.5, settle_timeout_s=20.0,
                 margin_deg=8.0, poll_s=0.2):
        self.config = config
        self.source = telemetry
        self.ssh = ssh
        self.grab_script = grab_script
        self.output_root = Path(output_root)
        self.speed, self.tolerance = speed, tolerance_deg
        self.hold, self.timeout = hold_s, settle_timeout_s
        self.margin_deg, self.poll = margin_deg, poll_s
        self.signs = np.asarray(config["robot"]["joint_mapping"]["signs"], dtype=float)
        self.offsets = np.asarray(config["robot"]["joint_mapping"]["offsets_deg"], dtype=float)
        self.state = {"busy": False, "status": "idle", "message": "Not started",
                      "done": 0, "total": 0, "current": None, "images": [],
                      "last_image": None, "folder": None}
        self._frame = None

    def snapshot(self):
        return dict(self.state)

    def image(self):
        return self._frame

    def close(self):
        pass

    def run(self, world, folder):
        """Execute every planned view; called from the simulation worker thread."""
        folder = Path(folder)
        views = []
        views_file = folder / "views.json"
        if views_file.exists():
            import json
            views = json.loads(views_file.read_text(encoding="utf-8"))
        if not views:
            raise RealRunError("The simulation produced no accepted views")

        start = self.source.read()
        if not start["enabled"] or start["moving"]:
            raise RealRunError("Robot must be enabled and idle")
        q_start = self.signs * np.asarray(start["joints_deg"], dtype=float) + self.offsets
        plan = execution_plan(world, views, q_start, self.config)
        if not plan:
            raise RealRunError("No view is reachable near the current pose")

        limits = np.degrees(world.kin.lower), np.degrees(world.kin.upper)
        real_dir = folder / "real"
        real_dir.mkdir(parents=True, exist_ok=True)
        self.state.update(busy=True, status="running", done=0, total=len(plan),
                          current=plan[0]["id"], folder=str(folder), images=[],
                          last_image=None, message=f"0/{len(plan)} stations")
        records = []
        try:
            for index, item in enumerate(plan, start=1):
                q_ctrl = (item["q_sim_deg"] - self.offsets) / self.signs
                self.state.update(current=item["id"], message=f"{index - 1}/{len(plan)} stations")
                ack = self._station(q_ctrl, *limits)
                image = self._capture(real_dir, item["id"])
                predicted = self._predicted_tcp(item["q_sim_deg"])
                records.append({"id": item["id"], "target_deg": q_ctrl.tolist(),
                                "achieved_deg": ack["achieved_deg"], "error_deg": ack["error_deg"],
                                "tcp_mm_deg": ack["tcp_mm_deg"], "predicted_tcp_mm": predicted,
                                "image": str(image.resolve().relative_to(self.output_root.resolve())).replace("\\", "/"),
                                "height_above_tray_m": item["height_above_tray_m"]})
                self.state.update(done=index, images=self.state["images"] + [records[-1]["image"]],
                                  last_image=records[-1]["image"], message=f"{index}/{len(plan)} stations")
            self._station((q_start - self.offsets) / self.signs, *limits)
            self.state.update(status="complete", message=f"{len(plan)}/{len(plan)} stations complete")
        except Exception:
            try:
                self.source.command("task_stop()")
            except Exception:  # noqa: BLE001
                logger.exception("task_stop after a failed real run also failed")
            self.state.update(status="failed")
            raise
        finally:
            (folder / "real_run.json").write_text(
                json.dumps({"timestamp_utc": datetime.now(timezone.utc).isoformat(),
                            "speed": self.speed, "records": records}, indent=2) + "\n",
                encoding="utf-8")
            self.state.update(busy=False, current=None)
        return records

    def _predicted_tcp(self, q_sim_deg):
        from .kinematics import Kinematics
        from .config import ROOT
        kin = Kinematics(ROOT / self.config["robot"]["urdf"], self.config["robot"]["flange_link"],
                         self.config["robot"]["base_position_B_m"])
        return (kin.fk(np.radians(q_sim_deg))[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])).tolist()

    def _station(self, target, lower, upper):
        target = np.asarray(target, dtype=float)
        margin = np.minimum(target - lower, upper - target)
        if margin.min() < self.margin_deg:
            raise RealRunError(f"{target.round(1).tolist()} leaves {margin.min():.1f} deg of margin")
        sample = self.source.read()
        if not sample["enabled"] or sample["moving"]:
            raise RealRunError("Robot must be enabled and idle")
        self.source.command("task_stop()")
        sleep(0.4)
        self.source.command("set_angles(" + ",".join(f"{value:.3f}" for value in target)
                            + f",{self.speed})")
        deadline = monotonic() + self.timeout
        stable = None
        while monotonic() < deadline:
            sleep(self.poll)
            sample = self.source.read()
            error = float(np.max(np.abs(np.asarray(sample["joints_deg"]) - target)))
            if not sample["moving"] and error <= self.tolerance:
                stable = stable or monotonic()
                if monotonic() - stable >= self.hold:
                    final = self.source.read()
                    return {"achieved_deg": final["joints_deg"],
                            "error_deg": float(np.max(np.abs(np.asarray(final["joints_deg"]) - target))),
                            "tcp_mm_deg": final["tcp_pose"]}
            else:
                stable = None
        self.source.command("task_stop()")
        raise RealRunError(f"Station {target.round(1).tolist()} not confirmed in {self.timeout:.0f} s")

    def _capture(self, folder, tag):
        from .real_capture import RemoteCapture
        capture = RemoteCapture(self.ssh, self.grab_script, REMOTE_DIR, folder)
        jpeg = capture.grab_jpeg(tag)
        self._frame = jpeg.read_bytes()
        return jpeg
