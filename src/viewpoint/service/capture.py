"""Execute a planned capture and persist frames with robot pose metadata."""

from __future__ import annotations

import json
from functools import partial
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.perception.camera import open_realsense, save_capture
from viewpoint.planning import matrix_to_euler_pose
from viewpoint.planning.config import validate_config
from viewpoint.robot.controller import execute_connected
from viewpoint.robot.workcell import Rectification, stream_signature

if TYPE_CHECKING:
    from collections import Counter
    from collections.abc import Callable
    from pathlib import Path
    from threading import Event

    from viewpoint.core.types import Record
    from viewpoint.planning.planner import MotionPoint
    from viewpoint.robot.controller import MotionArrival, RoboFlow
    from viewpoint.robot.workcell import Scene


def collect(
    robot: RoboFlow,
    serial: str | None,
    output: Path,
    scene: Scene,
    raw_config: Record,
    points: list[MotionPoint],
    counts: Counter[int],
    publish: Callable[[str, object], None],
    cancel: Event,
) -> list[MotionArrival]:
    cfg = validate_config(raw_config)
    if output.exists():
        raise FileExistsError(f"Capture output already exists: {output}")
    rgb = cfg["camera"]["rgb"]
    with open_realsense(serial, rgb_size=(rgb["width"], rgb["height"])) as camera:
        metadata, _, _ = camera.capture()
        signature = stream_signature(metadata)
        if scene.camera is not None and (
            scene.camera["serial"] != metadata["serial"]
            or not np.allclose(scene.camera["T_CD"], metadata["T_CD"], atol=1e-6)
        ):
            raise RuntimeError("Camera or its depth-to-color calibration changed; recapture the workcell")
        rectified = Rectification(metadata["rgb"], target=rgb)
        rectified.verify_food_coverage(points)
        if cancel.is_set():
            raise InterruptedError("Acquisition cancelled")
        output.mkdir(parents=True)
        plan = {
            "config": raw_config,
            "counts_by_layer": counts,
            "points": [
                {
                    "id": point.id,
                    "height_index": point.height_index,
                    "T_BC_target": point.candidate.T_BC_target,
                    "T_BF_target": point.candidate.T_BF_target,
                    "controller_tcp_mm_deg": matrix_to_euler_pose(
                        robot.settings.tcp_target(point), axes=robot.settings.axes, length_unit="mm", angle_unit="deg"
                    ),
                }
                for point in points
            ],
        }
        (output / "plan.json").write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")

        def capture(arrival: MotionArrival) -> None:
            metadata, images, _ = camera.capture()
            if stream_signature(metadata) != signature:
                raise RuntimeError("RealSense stream changed during acquisition")
            display = rectified.apply(images["rgb"])
            if rectified.maps is not None:
                images["rgb_rectified"] = display
                images["depth_rectified_z16"] = rectified.apply(images["depth_aligned_z16"], depth=True)
                metadata["rgb_rectified"] = rectified.intrinsics
            save_capture(output, arrival, metadata, images)
            publish("image", (display, f"Saved {arrival.id}"))

        return execute_connected(
            robot, points, cfg, on_capture=capture, cancel=cancel, on_joints=partial(publish, "joints")
        )
