"""Interleaved real acquisition: plan one viewpoint, execute it, repeat.

The runner is driven by the planner loop (``after_view``): as soon as one
viewpoint passes geometry, IK, collision, path and quality checks, the robot
moves there, the simulation waits for the station handshake and a real frame is
saved. Only then does planning continue, so the arm is never commanded to a
point that has not been validated, and the plan never gets ahead of the robot.

The runner shares the controller connection with the read-only telemetry loop so
the controller still sees one client.
"""

from __future__ import annotations

import json
import logging
from datetime import UTC, datetime
from pathlib import Path
from time import monotonic, sleep
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.simulation.config import ROOT
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray, Record
    from viewpoint.robot.telemetry import RoboFlowTelemetry
    from viewpoint.simulation.world import World

logger = logging.getLogger(__name__)

REMOTE_DIR = "~/realsense_ws/data/handeye_fk"


class RealRunError(RuntimeError):
    """A station or capture step failed; the caller must stop the robot."""


class RealRunner:
    def __init__(
        self,
        config: Record,
        telemetry: RoboFlowTelemetry,
        ssh: str,
        grab_script: str,
        output_root: str | Path = "outputs",
        *,
        speed: int = 400,
        tolerance_deg: float = 0.1,
        hold_s: float = 0.5,
        settle_timeout_s: float = 20.0,
        margin_deg: float = 8.0,
        poll_s: float = 0.2,
    ) -> None:
        self.config = config
        self.source = telemetry
        self.ssh = ssh
        self.grab_script = grab_script
        self.output_root = Path(output_root).resolve()
        self.speed, self.tolerance = speed, tolerance_deg
        self.hold, self.timeout = hold_s, settle_timeout_s
        self.margin_deg, self.poll = margin_deg, poll_s
        self.signs = np.asarray(config["robot"]["joint_mapping"]["signs"], dtype=np.float64)
        self.offsets = np.asarray(config["robot"]["joint_mapping"]["offsets_deg"], dtype=np.float64)
        self.kin = Kinematics(
            ROOT / config["robot"]["urdf"], config["robot"]["flange_link"], config["robot"]["base_position_B_m"]
        )
        self.lower, self.upper = np.degrees(self.kin.lower), np.degrees(self.kin.upper)
        self.state: Record = {
            "busy": False,
            "status": "idle",
            "message": "Not started",
            "done": 0,
            "total": 0,
            "current": None,
            "images": [],
            "last_image": None,
            "folder": None,
        }
        self._frame: bytes | None = None
        self._start_q: FloatArray | None = None
        self._folder: Path | None = None
        self._records: list[Record] = []

    def snapshot(self) -> Record:
        return dict(self.state)

    def image(self) -> bytes | None:
        return self._frame

    def close(self) -> None:
        pass

    # -- lifecycle ---------------------------------------------------------
    def begin(self, folder: str | Path, total: int) -> None:
        folder = Path(folder)
        self._folder = folder
        self._records = []
        self._real_dir = folder / "real"  # created lazily: run() requires an empty output
        sample = self.source.read()
        if not sample["enabled"] or sample["moving"]:
            raise RealRunError("Robot must be enabled and idle")
        self._start_q = np.asarray(sample["joints_deg"], dtype=np.float64)
        self.state.update(
            busy=True,
            status="running",
            done=0,
            total=int(total),
            current=None,
            images=[],
            last_image=None,
            speed=self.speed,
            folder=str(folder),
            message=f"0 stations, speed {self.speed}",
        )

    def execute_view(self, record: Record, world: World) -> Record:
        """Plan-then-execute hook: move to this view and grab a frame."""
        if self._start_q is None:
            raise RealRunError("RealRunner.begin was not called")
        q_model = np.degrees(np.asarray(record["q_target_rad"], dtype=np.float64))
        q_real = self._current_model_q()
        target = np.asarray(record["T_BF_target"], dtype=np.float64)
        best = None
        rng = np.random.default_rng(23)
        for q, _ in self.kin.solve(target, np.radians(q_real), rng, self.config["robot"]):
            if world.collision(q):
                continue
            distance = float(np.max(np.abs(np.degrees(q - np.radians(q_real)))))
            if best is None or distance < best[0]:
                best = (distance, q)
        chosen = q_model if best is None else np.degrees(best[1])
        q_ctrl = (chosen - self.offsets) / self.signs
        self.state["current"] = record["id"]
        try:
            ack = self._station(q_ctrl)
            jpeg = self._capture(record["id"])
        except Exception:
            try:
                self.source.command("task_stop()")
            except Exception:
                logger.exception("task_stop after a failed station also failed")
            self.state.update(status="failed", busy=False)
            raise
        predicted = (self.kin.fk(np.radians(chosen))[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])).tolist()
        entry = {
            "id": record["id"],
            "target_deg": q_ctrl.tolist(),
            "achieved_deg": ack["achieved_deg"],
            "error_deg": ack["error_deg"],
            "tcp_mm_deg": ack["tcp_mm_deg"],
            "predicted_tcp_mm": predicted,
            "image": str(jpeg.resolve().relative_to(self.output_root)).replace("\\", "/"),
            "height_above_tray_m": record.get("height_above_tray_m"),
        }
        self._records.append(entry)
        self.state.update(
            done=len(self._records),
            images=self.state["images"] + [entry["image"]],
            last_image=entry["image"],
            message=f"{len(self._records)} stations",
        )
        return entry

    def finish(self) -> None:
        if self._start_q is not None:
            self._station(self._start_q)
        if self._folder is not None:
            (self._folder / "real_run.json").write_text(
                json.dumps(
                    {
                        "timestamp_utc": datetime.now(UTC).isoformat(),
                        "speed": self.speed,
                        "records": self._records,
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
        self.state.update(
            busy=False, status="complete", current=None, message=f"{len(self._records)} stations complete"
        )

    # -- robot / camera ----------------------------------------------------
    def _current_model_q(self) -> FloatArray:
        sample = self.source.read()
        return np.asarray(
            self.signs * np.asarray(sample["joints_deg"], dtype=np.float64) + self.offsets, dtype=np.float64
        )

    def _station(self, target: FloatArray) -> Record:
        target = np.asarray(target, dtype=np.float64)
        margin = np.minimum(target - self.lower, self.upper - target)
        if margin.min() < self.margin_deg:
            raise RealRunError(f"{target.round(1).tolist()} leaves {margin.min():.1f} deg of margin")
        sample = self.source.read()
        if not sample["enabled"] or sample["moving"]:
            raise RealRunError("Robot must be enabled and idle")
        self.source.command("task_stop()")
        sleep(0.4)
        self.source.command("set_angles(" + ",".join(f"{value:.3f}" for value in target) + f",{self.speed})")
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
                    return {
                        "achieved_deg": final["joints_deg"],
                        "error_deg": float(np.max(np.abs(np.asarray(final["joints_deg"]) - target))),
                        "tcp_mm_deg": final["tcp_pose"],
                    }
            else:
                stable = None
        self.source.command("task_stop()")
        raise RealRunError(f"Station {target.round(1).tolist()} not confirmed in {self.timeout:.0f} s")

    def _capture(self, tag: str) -> Path:
        from viewpoint.acquisition.real_capture import RemoteCapture

        self._real_dir.mkdir(parents=True, exist_ok=True)
        capture = RemoteCapture(self.ssh, self.grab_script, REMOTE_DIR, self._real_dir)
        jpeg = capture.grab_jpeg(tag)
        self._frame = jpeg.read_bytes()
        return jpeg
