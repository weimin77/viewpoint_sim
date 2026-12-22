"""Input validation for geometry shared between camera and robot teams."""

from __future__ import annotations

import json
from copy import deepcopy
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.core.geometry import transform

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray, Record

BUNDLED_CONFIG_PATH = Path(__file__).with_name("config.json")
DEFAULT_CONFIG_PATH = Path("local/planning.local.json")

_SAMPLING_DEFAULTS = {
    "target_per_height": 4,
    "max_attempts_per_height": 180,
    "max_tilt_deg": 40,
    "min_axis_angle_deg": 6,
    "deduplicate_across_heights": False,
    "reference_up_B": [0, 1, 0],
    "image_margin_fraction": [0.1, 0.1],
    "z_jitter_m": 0.0,
}


def sampling_with_defaults(sampling: Record) -> Record:
    """Fill the common sampling settings for a meter-based configuration."""
    result = {**deepcopy(_SAMPLING_DEFAULTS), **sampling}
    result.setdefault("tray_min_ratio_by_height", [0.0] * len(result["heights_above_tray_m"]))
    return result


def load_config(path: str | Path | None = None) -> Record:
    """Read a JSON file, fill omitted settings and validate the result."""
    config_path = DEFAULT_CONFIG_PATH if path is None else Path(path)
    if config_path == DEFAULT_CONFIG_PATH and not config_path.exists():
        config_path = BUNDLED_CONFIG_PATH
    return validate_config(json.loads(config_path.read_text(encoding="utf-8")))


def _array(value: object, shape: tuple[int, ...], name: str) -> FloatArray:
    array = np.asarray(value, dtype=np.float64)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"{name} must be finite and have shape {shape}")
    return array


def rigid_transform(value: object, name: str) -> FloatArray:
    matrix = _array(value, (4, 4), name)
    rotation = matrix[:3, :3]
    if (
        not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
        or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
        or np.linalg.det(rotation) <= 0
    ):
        raise ValueError(f"{name} must be a rigid transform with a proper rotation")
    return matrix


def _millimeter_key(section: Record, name: str, millimeters: bool) -> str:
    mm_key = name + "_mm"
    if millimeters and name in section:
        if mm_key in section:
            raise ValueError(f"Specify only one of {name} and {mm_key}")
        section[mm_key] = section.pop(name)
    return mm_key


def _convert_length_fields(section: Record, millimeters: bool, **fields: str) -> None:
    for name, meter_key in fields.items():
        mm_key = _millimeter_key(section, name, millimeters)
        if mm_key not in section:
            continue
        if meter_key in section:
            raise ValueError(f"Specify only one of {mm_key} and {meter_key}")
        value = section.pop(mm_key)
        section[meter_key] = None if value is None else (np.asarray(value, dtype=np.float64) / 1000.0).tolist()


def _transform_from_mm(value: object, name: str) -> FloatArray:
    matrix = rigid_transform(value, name).copy()
    matrix[:3, 3] /= 1000.0
    return matrix


def validate_config(cfg: Record) -> Record:
    cfg = deepcopy(cfg)
    units = cfg.get("units", "m_rad")
    if units not in ("mm", "mm_rad", "m_rad"):
        raise ValueError('units must be "mm", "mm_rad" or "m_rad"')
    millimeters = units in ("mm", "mm_rad")
    cfg["units"] = "m_rad"
    cfg.setdefault("seed", 20261106)
    cam, roi, sampling = cfg["camera"], cfg["roi"], cfg["sampling"]
    _convert_length_fields(cam, millimeters, depth_range="depth_range_m")
    _convert_length_fields(
        roi,
        millimeters,
        food_min_B="food_min_B",
        food_max_B="food_max_B",
        tray_corners_B="tray_corners_B",
        tray_z_B="tray_z_B_m",
        margin="margin_m",
    )
    _convert_length_fields(
        sampling,
        millimeters,
        x_B="x_B_m",
        y_B="y_B_m",
        heights_above_tray="heights_above_tray_m",
        z_jitter="z_jitter_m",
    )
    if "mount" in cam:
        _convert_length_fields(cam["mount"], millimeters, translation_F="translation_F_m")
    for name in ("T_FC", "T_CD"):
        mm_key = _millimeter_key(cam, name, millimeters)
        if mm_key in cam:
            if name in cam:
                raise ValueError(f"Specify only one of camera.{mm_key} and camera.{name}")
            cam[name] = _transform_from_mm(cam.pop(mm_key), f"camera.{mm_key}").tolist()
    cfg["sampling"] = sampling = sampling_with_defaults(sampling)
    heights = sampling["heights_above_tray_m"]
    roi.setdefault("margin_m", 0.003)
    aligned = cam.pop("aligned_to_rgb", False)
    if type(aligned) is not bool:
        raise ValueError("camera.aligned_to_rgb must be true or false")
    if aligned:
        if "depth" in cam or "T_CD" in cam:
            raise ValueError("Use aligned_to_rgb or specify depth and T_CD")
        cam["depth"] = deepcopy(cam["rgb"])
        cam["T_CD"] = np.eye(4).tolist()
    elif "depth" not in cam or "T_CD" not in cam:
        raise ValueError("Specify camera.depth and T_CD, or use aligned_to_rgb")
    for stream in ("rgb", "depth"):
        intr = cam[stream]
        values = _array([intr[k] for k in ("width", "height", "fx", "fy", "cx", "cy")], (6,), f"camera.{stream}")
        width, height, fx, fy, cx, cy = values
        if min(width, height, fx, fy) <= 0 or width % 1 or height % 1 or not (0 <= cx < width and 0 <= cy < height):
            raise ValueError(f"Invalid {stream} pinhole intrinsics")
        if np.any(np.asarray(intr.get("coeffs", []), dtype=np.float64) != 0):
            raise ValueError(f"camera.{stream} must describe a rectified stream")
    rigid_transform(cam["T_CD"], "camera.T_CD")
    near, far = _array(cam["depth_range_m"], (2,), "camera.depth_range_m")
    if not 0 < near < far:
        raise ValueError("Invalid optical depth range")

    lo = _array(roi["food_min_B"], (3,), "roi.food_min_B")
    hi = _array(roi["food_max_B"], (3,), "roi.food_max_B")
    corners = _array(roi["tray_corners_B"], (4, 3), "roi.tray_corners_B")
    if "tray_z_B_m" not in roi:
        if np.ptp(corners[:, 2]) > 0.001:
            name = "tray_z_B" if millimeters else "tray_z_B_m"
            raise ValueError(f"Specify roi.{name} when corner heights span more than 1 mm")
        roi["tray_z_B_m"] = float(corners[:, 2].mean())
    _array(roi["tray_z_B_m"], (), "roi.tray_z_B_m")
    if np.any(lo >= hi) or _array(roi["margin_m"], (), "roi.margin_m") < 0:
        raise ValueError("Invalid food ROI or margin")
    for key in ("x_B_m", "y_B_m"):
        start, end = _array(sampling[key], (2,), key)
        if start >= end:
            raise ValueError(f"{key} must be increasing")

    jitter = _array(sampling["z_jitter_m"], (), "z_jitter_m")
    if not len(heights) or jitter < 0 or np.any(_array(heights, (len(heights),), "heights") <= jitter):
        raise ValueError("Expected positive heights above the maximum Z jitter")
    ratios = _array(sampling["tray_min_ratio_by_height"], (len(heights),), "tray ratios")
    margin = _array(sampling["image_margin_fraction"], (2,), "image margin")
    if np.any((ratios < 0) | (ratios > 1)) or np.any((margin < 0) | (margin >= 0.5)):
        raise ValueError("Invalid tray ratios or image margins")
    up = _array(sampling["reference_up_B"], (3,), "reference_up_B")
    if not np.any(up) or not all(0 <= sampling[key] <= 180 for key in ("max_tilt_deg", "min_axis_angle_deg")):
        raise ValueError("Invalid reference up vector or angle limits")
    for name in ("target_per_height", "max_attempts_per_height"):
        if type(sampling[name]) is not int or sampling[name] < 1:
            raise ValueError(f"{name} must be a positive integer")
    limits = cfg.setdefault("arrival", {})
    _convert_length_fields(limits, millimeters, max_position_error="max_position_error_m")
    for key in ("max_position_error_m", "max_rotation_error_deg"):
        value = limits.setdefault(key, None)
        if value is not None and _array(value, (), key) < 0:
            raise ValueError(f"{key} must be nonnegative or null")
    return cfg


def mount_transform(cfg: Record) -> FloatArray:
    cam = cfg["camera"]
    if "T_FC" in cam:
        return rigid_transform(cam["T_FC"], "camera.T_FC")
    mount = cam["mount"]
    return transform(
        _array(mount["translation_F_m"], (3,), "translation_F_m"), _array(mount["rpy_FC_rad"], (3,), "rpy_FC_rad")
    )
