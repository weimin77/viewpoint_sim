from __future__ import annotations

import copy
import json
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.calibration import CalibrationError, compose_camera_mount, rigid_metrics
from viewpoint.core.geometry import transform
from viewpoint.planning.config import sampling_with_defaults

if TYPE_CHECKING:
    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray, Record

ROOT = Path(__file__).resolve().parents[1]

_DEFAULT_CONFIG_PATH = ROOT / "configs/default.json"
_DEFAULTS = {
    "units": "m_rad",
    "engine": "mujoco",
    "schema_version": 2,
    "seed": 20261106,
    "robot": {
        "model": "myCobot Pro 630",
        "urdf": "assets/mycobot_pro_630/mycobot_pro_630.urdf",
        "srdf": "assets/mycobot_pro_630/mycobot.srdf",
        "flange_link": "link6",
        "joint_mapping": {
            "signs": [1, 1, 1, 1, 1, 1],
            "offsets_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "verified": False,
        },
        "tool": {
            "T_flange_tcp_mm": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
            "verified": False,
        },
        "ik_starts": 8,
        "ik_position_tolerance_m": 0.0005,
        "ik_rotation_tolerance_deg": 0.1,
        "joint_limit_margin_rad": 0.01,
        "min_scaled_jacobian_singular_value": 0.003,
    },
    "roi": {"margin_m": 0.003},
    "motion": {
        "edge_resolution_rad": 0.025,
        "rrt_step_rad": 0.18,
        "rrt_iterations": 500,
        "replay_seconds_per_edge": 0.05,
        "execution_mode": "position_control",
        "timestep_s": 0.002,
        "max_joint_speed_rad_s": 0.45,
        "max_joint_accel_rad_s2": 1.0,
        "settle_timeout_s": 4.0,
        "settle_joint_error_rad": 0.0005,
        "settle_velocity_rad_s": 0.003,
        "settle_hold_s": 0.1,
    },
    "quality": {
        "min_visible_fraction_per_food": 0.9,
        "min_valid_depth_fraction": 0.98,
        "min_food_pixels": 100,
        "min_food_bbox_side_px": 6,
        "crop_padding_px": 10,
        "visibility_mode": "report",
    },
    "postprocess": {"crop_mode": "none", "crop_padding_px": 10},
}


def _read_json(path: str | Path) -> Record:
    config: Record = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("Expected a JSON object")
    return config


def _merge(base: Record, overrides: Record) -> Record:
    """Overlay nested objects and replace arrays and scalar values."""
    result = copy.deepcopy(base)
    for key, value in overrides.items():
        if isinstance(result.get(key), dict) and isinstance(value, dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _expand_config(cfg: Record) -> Record:
    if "extends" in cfg:
        if cfg["extends"] != "default":
            raise ValueError('extends must be "default"')
        cfg = _merge(_read_json(_DEFAULT_CONFIG_PATH), {key: value for key, value in cfg.items() if key != "extends"})
    cfg = _merge(_DEFAULTS, cfg)

    cam = cfg["camera"]
    aligned = cam.pop("aligned_to_rgb", False)
    if type(aligned) is not bool:
        raise ValueError("camera.aligned_to_rgb must be true or false")
    if aligned:
        if "depth" in cam or "T_CD" in cam:
            raise ValueError("Use aligned_to_rgb or specify depth and T_CD")
        cam["depth"] = copy.deepcopy(cam["rgb"])
        cam["T_CD"] = np.eye(4, dtype=int).tolist()
    elif "depth" not in cam or "T_CD" not in cam:
        raise ValueError("Specify camera.depth and camera.T_CD, or use aligned_to_rgb")

    roi = cfg["roi"]
    if "tray_z_B_m" not in roi:
        corners = np.asarray(roi["tray_corners_B"], dtype=np.float64)
        if corners.shape != (4, 3) or not np.isfinite(corners).all():
            raise ValueError("Expected four finite 3D tray corners")
        if np.ptp(corners[:, 2]) > 0.001:
            raise ValueError("Specify roi.tray_z_B_m when corner heights span more than 1 mm")
        roi["tray_z_B_m"] = float(corners[:, 2].mean())
    cfg["sampling"] = sampling_with_defaults(cfg["sampling"])
    _bind_camera_mount(cfg)
    return cfg


def _bind_camera_mount(cfg: Record) -> None:
    """Resolve camera.hand_eye / camera.T_FC / camera.mount into one matrix.

    The resolved matrix is stored in the expanded configuration so capture
    metadata and reports record the exact mount that produced the images.
    """
    cam, robot = cfg["camera"], cfg["robot"]
    if "hand_eye" in cam:
        mount, report = compose_camera_mount(cam, robot)
        cam["mount_matrix_m"] = mount.tolist()
        cam["mount_source"] = "hand_eye"
        cam["hand_eye_report"] = report
        return
    if "T_FC" in cam:
        matrix = np.asarray(cam["T_FC"], dtype=np.float64)
        metrics = rigid_metrics(matrix)
        if not metrics["rigid"]:
            raise CalibrationError(
                "camera.T_FC is not a proper rigid transform: "
                f"det={metrics['determinant']:.9f}, "
                f"|RtR-I|F={metrics['orthonormality_error']:.3e}"
            )
        cam["mount_matrix_m"] = matrix.tolist()
        cam["mount_source"] = "T_FC"
        return
    if "mount" in cam:
        mount = cam["mount"]
        cam["mount_matrix_m"] = transform(mount["translation_F_m"], mount["rpy_FC_rad"]).tolist()
        cam["mount_source"] = "mount"
        return
    if "mount_matrix_m" in cam:
        cam["mount_source"] = cam.get("mount_source", "matrix")
        return
    raise ValueError("Specify camera.hand_eye, camera.T_FC or camera.mount")


def load_config(path: str | Path | None = None) -> Record:
    return validate_config(_read_json(path if path else _DEFAULT_CONFIG_PATH))


def validate_config(cfg: Record) -> Record:
    cfg = _expand_config(cfg)
    if cfg["units"] != "m_rad" or cfg["engine"] != "mujoco" or cfg["robot"]["model"] != "myCobot Pro 630":
        raise ValueError("Expected MuJoCo / myCobot Pro 630, lengths in meters and angles in radians")
    mapping = cfg["robot"]["joint_mapping"]
    signs = np.asarray(mapping.get("signs"), dtype=np.float64)
    offsets = np.asarray(mapping.get("offsets_deg"), dtype=np.float64)
    if (
        signs.shape != (6,)
        or not np.isin(signs, (-1.0, 1.0)).all()
        or offsets.shape != (6,)
        or not np.isfinite(offsets).all()
        or type(mapping.get("verified")) is not bool
    ):
        raise ValueError(
            "robot.joint_mapping needs six +/-1 signs, six finite offsets in degrees, and a boolean verified flag"
        )
    cam = cfg["camera"]
    if cam["rgb"] != cam["depth"] or not np.allclose(cam["T_CD"], np.eye(4)):
        raise ValueError("This version requires aligned RGB/Depth with equal intrinsics and T_CD=I")
    for c in [cam["rgb"], cam["depth"]]:
        if min(c["width"], c["height"], c["fx"], c["fy"]) <= 0:
            raise ValueError("Invalid camera dimensions/intrinsics")
        if not (0 <= c["cx"] < c["width"] and 0 <= c["cy"] < c["height"]):
            raise ValueError("Invalid principal point")
    lo, hi = np.array(cfg["roi"]["food_min_B"]), np.array(cfg["roi"]["food_max_B"])
    if not np.all(lo < hi):
        raise ValueError("Invalid Food ROI")
    if not 0 < cam["depth_range_m"][0] < cam["depth_range_m"][1]:
        raise ValueError("Invalid depth range")
    s = cfg["sampling"]
    if len(s["tray_min_ratio_by_height"]) != len(s["heights_above_tray_m"]):
        raise ValueError("One tray threshold is required per height")
    if s["target_per_height"] < 1 or s["max_attempts_per_height"] < 1 or not s["heights_above_tray_m"]:
        raise ValueError("Invalid sampling counts")
    if s["z_jitter_m"] < 0 or any(h <= s["z_jitter_m"] for h in s["heights_above_tray_m"]):
        raise ValueError("Invalid height/jitter")
    if any(s[k][0] >= s[k][1] for k in ["x_B_m", "y_B_m"]):
        raise ValueError("Invalid XY range")
    if not 0 <= s["min_axis_angle_deg"] <= 180:
        raise ValueError("Invalid axis angle")
    if cfg["postprocess"]["crop_mode"] not in ["none", "tray_roi"]:
        raise ValueError("crop_mode must be none or tray_roi")
    if cfg["motion"]["execution_mode"] not in ["kinematic", "position_control"]:
        raise ValueError("Invalid execution mode")
    if cfg["motion"]["edge_resolution_rad"] <= 0 or cfg["motion"]["collision_margin_m"] < 0:
        raise ValueError("Invalid motion settings")
    for f in cfg["scene"]["foods"]:
        half = np.array(f["size_m"]) / 2 if f["shape"] == "box" else np.repeat(f["radius_m"], 3)
        p = np.array(f["position_B_m"])
        if np.any(p - half < lo - 1e-6) or np.any(p + half > hi + 1e-6):
            raise ValueError(f"Food {f['name']} is outside the ROI")
    return cfg


def joint_mapping(cfg: Record) -> tuple[FloatArray, FloatArray]:
    """Return ``(signs, offsets_deg)`` for the controller to URDF joint mapping."""
    mapping = cfg["robot"]["joint_mapping"]
    return np.asarray(mapping["signs"], dtype=np.float64), np.asarray(mapping["offsets_deg"], dtype=np.float64)


def apply_joint_mapping(cfg: Record, joints_deg: ArrayLike) -> FloatArray:
    """Convert six controller joint angles (deg) to URDF joint angles (deg)."""
    signs, offsets = joint_mapping(cfg)
    values = np.asarray(joints_deg, dtype=np.float64)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("Expected six finite controller joint angles in degrees")
    return signs * values + offsets


def mount_transform(cfg: Record) -> FloatArray:
    cam = cfg["camera"]
    matrix = cam.get("mount_matrix_m")
    if matrix is not None:
        return np.asarray(matrix, dtype=np.float64)
    if "hand_eye" in cam:
        return compose_camera_mount(cam, cfg.get("robot", {}))[0]
    if "T_FC" in cam:
        return np.asarray(cam["T_FC"], dtype=np.float64)
    m = cam["mount"]
    return transform(m["translation_F_m"], m["rpy_FC_rad"])


def clone(cfg: Record) -> Record:
    return copy.deepcopy(cfg)
