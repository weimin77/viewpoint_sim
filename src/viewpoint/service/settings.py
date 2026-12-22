"""Local workstation preferences and device setup."""

from __future__ import annotations

import json
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.perception.camera import open_realsense, resolve_serial
from viewpoint.planning.config import validate_config
from viewpoint.robot.controller import Settings
from viewpoint.robot.workcell import Rectification, read_planning_config, set_camera_config, write_json

if TYPE_CHECKING:
    from collections import Counter
    from collections.abc import Callable

    from viewpoint.core.types import FloatArray, Record

ROBOT_PATH = Path("local/robot_config.json")
PREFERENCES_PATH = Path("local/workstation.local.json")
ROBOT_ADVANCED_FIELDS = {
    "position_tolerance_mm": "Position tolerance (mm)",
    "rotation_tolerance_deg": "Rotation tolerance (deg)",
    "timeout_s": "Move timeout (s)",
    "poll_interval_s": "Poll interval (s)",
    "settle_s": "Settle time (s)",
}
SAMPLING_FIELDS = {
    "x_B": "X range in B (mm, min max)",
    "y_B": "Y range in B (mm, min max)",
    "max_attempts_per_height": "Max attempts per layer",
    "max_tilt_deg": "Max camera tilt (deg)",
    "min_axis_angle_deg": "Min optical-axis separation (deg)",
}


def read_robot_config(path: str | Path) -> Record:
    path = Path(path)
    identity = np.eye(4).tolist()
    fields = Settings.__dataclass_fields__
    defaults: Record = dict(
        host=None,
        speed=None,
        axes=None,
        T_base_B=identity,
        T_F_tcp=identity,
        **{key: fields[key].default for key in ROBOT_ADVANCED_FIELDS},
    )
    if path.is_file():
        defaults.update(json.loads(path.read_text(encoding="utf-8")))
    elif path != ROBOT_PATH:
        raise FileNotFoundError(path)
    return defaults


def read_preferences(planning_config: Record, path: str | Path = PREFERENCES_PATH) -> Record:
    path = Path(path)
    sampling = planning_config["sampling"]
    count = sampling.get("target_per_height", 4)
    layers = [
        [height, count]
        for height in sampling.get("heights_above_tray", sampling.get("heights_above_tray_mm", (261, 360, 420)))
    ]
    defaults: Record = dict(
        robot_path=str(ROBOT_PATH),
        serial="",
        matrix_unit="mm",
        cloud_unit="",
        output="outputs/real_run_01",
        layers=layers,
        sampling={},
        cloud_transform=None,
    )
    if path.is_file():
        defaults.update(json.loads(path.read_text(encoding="utf-8")))
    return defaults


def save_workstation_settings(
    robot: Record, preferences: Record, *, intrinsics: Record, depth_range: list[float]
) -> None:
    planning = read_planning_config()
    planning["camera"].update(rgb=intrinsics, depth_range=depth_range)
    for key in ("depth_range_mm", "depth_range_m"):
        planning["camera"].pop(key, None)
    sampling = planning["sampling"]
    sampling.pop("heights_above_tray_mm", None)
    sampling.pop("tray_min_ratio_by_height", None)
    options = preferences["sampling"]
    for key in ("x_B", "y_B"):
        if key in options:
            sampling.pop(f"{key}_mm", None)
            sampling.pop(f"{key}_m", None)
    sampling.update(heights_above_tray=[height for height, _ in preferences["layers"]], **options)
    validate_config(planning)

    set_camera_config(intrinsics=intrinsics, depth_range=depth_range)
    write_json(preferences["robot_path"], robot)
    write_json(PREFERENCES_PATH, preferences)


def read_camera_setup(serial: str | None) -> tuple[str, Record]:
    serial = resolve_serial(serial)
    with open_realsense(serial) as stream:
        camera, _, _ = stream.capture()
    return serial, Rectification(camera["rgb"]).intrinsics


def entered_number(text: str, label: str, convert: Callable[[str], float] = float) -> float:
    if not text.strip():
        raise ValueError(f"Enter {label}")
    try:
        value = convert(text)
    except ValueError as error:
        kind = "a whole number" if convert is int else "a number"
        raise ValueError(f"{label} must be {kind}") from error
    if convert is float and not np.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return value


def plan_summary(layers: list[tuple[float, int]], achieved: Counter[int], tray_xy: FloatArray) -> str:
    requested = sum(count for _, count in layers)
    generated = sum(achieved.values())
    per_layer = "   ·   ".join(
        f"{height:g} mm: {achieved.get(i, 0)}/{count}" for i, (height, count) in enumerate(layers)
    )
    summary = f"Generated {generated}/{requested} poses\n{per_layer}"
    if generated < requested:
        width, length = np.ptp(tray_xy, axis=0)
        summary += f"\nTray XY: {width:.4g} × {length:.4g} mm. Check cloud units and sampling options."
    return summary
