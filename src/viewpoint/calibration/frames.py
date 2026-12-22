"""Offline hand-eye calibration and robot frame composition.

Everything here is pure NumPy plus the URDF kinematics chain: no socket is
opened and no robot command is produced. The module turns the archived hand-eye
result ``H = T_TCP<-camera`` and an explicitly declared flange-to-TCP transform
``F`` into the flange-to-camera mount ``T_FC = F @ H`` used by the MuJoCo model,
and reports how far each matrix is from a proper rigid transform.

Archived calibration files are never rewritten. A matrix that fails the rigid
check is kept as-is under ``rigid_policy: "report"``, projected onto the nearest
rotation under ``"project"``, or rejected under ``"reject"``.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pathlib import Path

    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray, Record

if TYPE_CHECKING:
    pass

logger = logging.getLogger(__name__)

# A proper rigid transform has an orthonormal rotation with det +1 and a
# [0, 0, 0, 1] bottom row. The tolerance matches the shared planner's
# ``viewpoint.planning.config.rigid_transform`` so both chains agree on what
# "rigid" means.
RIGID_ATOL = 1e-6
POLICIES = ("report", "project", "reject")


class CalibrationError(ValueError):
    """A frame, matrix or policy value cannot be used as configured."""


def _as_matrix(value: object, name: str) -> FloatArray:
    import numpy as np

    try:
        matrix = np.array(value, dtype=np.float64)
    except (TypeError, ValueError):
        raise CalibrationError(f"{name} must be a numeric 4x4 matrix") from None
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise CalibrationError(f"{name} must be a finite 4x4 matrix")
    return matrix


def rigid_metrics(matrix: FloatArray, *, atol: float = RIGID_ATOL) -> Record:
    """Return the rigidity diagnostics of a 4x4 matrix.

    ``rigid`` uses the same per-element tolerance as the shared planner, so a
    matrix accepted here is also accepted by ``viewpoint.planning``.
    """
    import numpy as np

    matrix = _as_matrix(matrix, "transform")
    rotation = matrix[:3, :3]
    gram = rotation.T @ rotation
    identity = np.eye(3)
    determinant = float(np.linalg.det(rotation))
    bottom = np.array([0.0, 0.0, 0.0, 1.0])
    return {
        "determinant": determinant,
        "orthonormality_error": float(np.linalg.norm(gram - identity)),
        "max_orthonormality_deviation": float(np.max(np.abs(gram - identity))),
        "bottom_row_error": float(np.max(np.abs(matrix[3] - bottom))),
        "proper_rotation": bool(determinant > 0),
        "rigid": bool(
            np.allclose(gram, identity, atol=atol, rtol=0)
            and abs(determinant - 1.0) <= atol
            and np.allclose(matrix[3], bottom, atol=atol, rtol=0)
        ),
    }


def project_transform(matrix: FloatArray) -> tuple[FloatArray, float]:
    """Return the nearest proper rigid transform and the correction magnitude.

    The rotation is replaced by the closest orthonormal matrix (SVD), with the
    determinant forced to +1, and the bottom row is reset. The translation is
    not touched.
    """
    import numpy as np

    matrix = _as_matrix(matrix, "transform")
    projected = matrix.copy()
    u, _, vt = np.linalg.svd(matrix[:3, :3])
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u = u.copy()
        u[:, -1] *= -1
        rotation = u @ vt
    projected[:3, :3] = rotation
    projected[3] = [0.0, 0.0, 0.0, 1.0]
    correction = float(np.linalg.norm(projected[:3, :3] - matrix[:3, :3]))
    return projected, correction


@dataclass(frozen=True)
class NormalizedTransform:
    """A validated 4x4 transform with both its input and meter form kept."""

    name: str
    matrix_input: FloatArray
    matrix_m: FloatArray
    unit: str
    policy: str
    metrics: Record
    input_metrics: Record
    projected: bool = False
    correction: float = 0.0


def _exactly_rigid(matrix: FloatArray, atol: float = 1e-12) -> bool:
    import numpy as np

    gram = matrix[:3, :3].T @ matrix[:3, :3]
    return bool(
        np.allclose(gram, np.eye(3), atol=atol, rtol=0)
        and abs(float(np.linalg.det(matrix[:3, :3])) - 1.0) <= atol
        and np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=atol, rtol=0)
    )


def normalize_transform(value: object, name: str, *, unit: str = "mm", policy: str = "report") -> NormalizedTransform:
    """Validate one 4x4 matrix and express its translation in meters.

    ``value`` is read in ``unit`` ("mm" or "m"). Under ``policy="project"`` the
    rotation is always replaced by its nearest orthonormal form when it is not
    exact to machine precision, so downstream inverse and quaternion code can
    treat the result as a proper rigid transform. The input matrix is kept for
    audit and the correction magnitude is reported.
    """
    if policy not in POLICIES:
        raise CalibrationError(f"{name}: rigid_policy must be one of {', '.join(POLICIES)}")
    if unit not in ("mm", "m"):
        raise CalibrationError(f"{name}: unit must be 'mm' or 'm'")
    matrix = _as_matrix(value, name)
    metrics = rigid_metrics(matrix)
    input_metrics = metrics
    projected, correction = (matrix, 0.0)
    if policy == "project" and not _exactly_rigid(matrix):
        projected, correction = project_transform(matrix)
        metrics = rigid_metrics(projected)
        if input_metrics["rigid"]:
            logger.info(
                "%s is nearly rigid (det=%.9f, |RtR-I|F=%.3e); projected onto the nearest rotation (correction %.3e)",
                name,
                input_metrics["determinant"],
                input_metrics["orthonormality_error"],
                correction,
            )
        else:
            logger.warning(
                "%s is not rigid (det=%.9f, |RtR-I|F=%.3e); projected onto the nearest rotation (correction %.3e)",
                name,
                input_metrics["determinant"],
                input_metrics["orthonormality_error"],
                correction,
            )
    elif not metrics["rigid"]:
        detail = (
            f"det={metrics['determinant']:.9f}, "
            f"|RtR-I|F={metrics['orthonormality_error']:.3e}, "
            f"bottom_row_error={metrics['bottom_row_error']:.3e}"
        )
        if policy == "reject":
            raise CalibrationError(f"{name} is not a proper rigid transform: {detail}")
        logger.warning(
            "%s is not a proper rigid transform (%s); kept unchanged because rigid_policy is 'report'", name, detail
        )
    matrix_m = projected.copy()
    if unit == "mm":
        matrix_m[:3, 3] /= 1000.0
    return NormalizedTransform(
        name=name,
        matrix_input=matrix,
        matrix_m=matrix_m,
        unit=unit,
        policy=policy,
        metrics=metrics,
        input_metrics=input_metrics,
        projected=bool(correction),
        correction=correction,
    )


def _identity_mm() -> list[list[float]]:
    return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def compose_camera_mount(camera: Record, robot: Record | None = None) -> tuple[FloatArray, Record]:
    """Compose ``T_flange<-camera = T_flange<-TCP @ T_TCP<-camera``.

    ``camera["hand_eye"]`` holds the archived result and ``robot["tool"]`` holds
    the declared flange-to-TCP transform. Returns ``(mount_m, report)`` where the
    report is JSON-serialisable and kept in the expanded configuration and in
    capture metadata.
    """
    hand_eye = camera.get("hand_eye")
    if not isinstance(hand_eye, dict):
        raise CalibrationError("camera.hand_eye must be an object")
    if "T_tcp_camera_mm" not in hand_eye:
        raise CalibrationError("camera.hand_eye.T_tcp_camera_mm is required")
    policy = hand_eye.get("rigid_policy", "report")
    verified = hand_eye.get("verified", False)
    if not isinstance(verified, bool):
        raise CalibrationError("camera.hand_eye.verified must be true or false")

    hand = normalize_transform(hand_eye["T_tcp_camera_mm"], "camera.hand_eye.T_tcp_camera_mm", unit="mm", policy=policy)
    tool_block = (robot or {}).get("tool") or {}
    if not isinstance(tool_block, dict):
        raise CalibrationError("robot.tool must be an object")
    tool_verified = tool_block.get("verified", False)
    if not isinstance(tool_verified, bool):
        raise CalibrationError("robot.tool.verified must be true or false")
    tool = normalize_transform(
        tool_block.get("T_flange_tcp_mm", _identity_mm()), "robot.tool.T_flange_tcp_mm", unit="mm", policy=policy
    )
    mount = tool.matrix_m @ hand.matrix_m
    report = {
        "source": "hand_eye",
        "resolution": hand_eye.get("resolution"),
        "description": hand_eye.get("description"),
        "policy": policy,
        "hand_eye_verified": verified,
        "tool_verified": tool_verified,
        "T_tcp_camera_mm": hand.matrix_input.tolist(),
        "T_tcp_camera_m": hand.matrix_m.tolist(),
        "T_flange_tcp_mm": tool.matrix_input.tolist(),
        "T_flange_camera_m": mount.tolist(),
        "hand_eye_metrics": hand.metrics,
        "hand_eye_input_metrics": hand.input_metrics,
        "tool_metrics": tool.metrics,
        "tool_input_metrics": tool.input_metrics,
        "composed_metrics": rigid_metrics(mount),
        "projected": hand.projected or tool.projected,
        "correction": hand.correction + tool.correction,
    }
    return mount, report


def declared_base_frame(robot: Record | None) -> Record | None:
    """Return the declared model-base to controller-base relation, if any."""
    import numpy as np

    block = (robot or {}).get("base")
    if not isinstance(block, dict) or "T_model_base_controller_base_mm" not in block:
        return None
    values = np.array(block["T_model_base_controller_base_mm"], dtype=np.float64)
    metrics = rigid_metrics(values)
    if not metrics["rigid"]:
        raise CalibrationError(
            "robot.base.T_model_base_controller_base_mm is not a proper "
            f"rigid transform: det={metrics['determinant']:.9f}, "
            f"|RtR-I|F={metrics['orthonormality_error']:.3e}"
        )
    return {
        "T_model_base_controller_base_mm": values.tolist(),
        "verified": bool(block.get("verified", False)),
        "applied": False,
        "note": "Declared only: the model does not use this transform until the "
        "joint mapping and tool offset are verified.",
    }


def euler_zyx_matrix(pose_mm_deg: ArrayLike) -> FloatArray:
    """Build a 4x4 from ``[x, y, z, rx, ry, rz]`` with R = Rz(rz) Ry(ry) Rx(rx)."""
    import numpy as np

    values = np.asarray(pose_mm_deg, dtype=np.float64)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise CalibrationError("Expected six finite values [x, y, z, rx, ry, rz]")
    rx, ry, rz = np.radians(values[3:])
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    rotation = np.array(
        [
            [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
            [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
            [-sy, cy * sx, cy * cx],
        ]
    )
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = values[:3]
    return matrix


def frame_report(
    config: str | Path | None = None, joints_deg: ArrayLike | None = None, controller_tcp: ArrayLike | None = None
) -> Record:
    """Describe the calibration chain and, optionally, one simulated pose.

    ``controller_tcp`` is the controller's base-frame TCP pose ``[x, y, z, rx,
    ry, rz]`` in mm/deg; when given, the report also shows where the camera
    would be in the controller base frame through H alone. Comparing the two
    camera positions is a *diagnostic only* until the joint mapping and the
    base relation are verified.
    """
    import numpy as np

    from viewpoint.simulation.config import ROOT, load_config, mount_transform
    from viewpoint.simulation.kinematics import Kinematics

    cfg = load_config(config)
    camera, robot = cfg["camera"], cfg["robot"]
    mount = mount_transform(cfg)
    mount_mm = mount.copy()
    mount_mm[:3, 3] *= 1000.0
    report = {
        "config": str(config) if config is not None else "defaults",
        "camera_mount_source": camera.get("mount_source", "mount"),
        "intrinsics": {key: camera["rgb"][key] for key in ("width", "height", "fx", "fy", "cx", "cy")},
        "T_flange_camera_m": mount.tolist(),
        "T_flange_camera_mm": mount_mm.tolist(),
        "composed_metrics": rigid_metrics(mount),
    }
    hand_eye = camera.get("hand_eye_report")
    if hand_eye is not None:
        report["hand_eye"] = hand_eye
    base = declared_base_frame(robot)
    if base is not None:
        report["base_declared"] = base

    kinematics = Kinematics(ROOT / robot["urdf"], robot["flange_link"], robot["base_position_B_m"])
    q = np.radians(joints_deg) if joints_deg is not None else np.array(robot["home_q_rad"], dtype=np.float64)
    T_BF = kinematics.fk(q)
    T_BC = T_BF @ mount
    report["pose"] = {
        "joints_deg": np.degrees(q).tolist(),
        "T_BF_m": T_BF.tolist(),
        "T_BC_m": T_BC.tolist(),
        "flange_position_B_mm": (T_BF[:3, 3] * 1000).tolist(),
        "camera_position_B_mm": (T_BC[:3, 3] * 1000).tolist(),
    }

    if controller_tcp is not None:
        if hand_eye is None:
            raise CalibrationError("controller_tcp requires camera.hand_eye")
        T_base_tcp = euler_zyx_matrix(controller_tcp)
        T_base_tcp[:3, 3] /= 1000.0
        T_base_camera = T_base_tcp @ np.array(hand_eye["T_tcp_camera_m"], dtype=np.float64)
        report["controller"] = {
            "tcp_mm_deg": np.asarray(controller_tcp, dtype=np.float64).tolist(),
            "camera_position_base_mm": (T_base_camera[:3, 3] * 1000).tolist(),
        }
        offset = (T_BC[:3, 3] - T_base_camera[:3, 3]) * 1000
        report["diagnostic_offset_mm"] = {
            "vector": offset.tolist(),
            "distance": float(np.linalg.norm(offset)),
            "note": "Diagnostic only: the model base, joint mapping and flange-to-TCP "
            "transform are still unverified, so this is not a residual.",
        }
    return report


def format_frame_report(report: Record) -> str:
    """Render a :func:`frame_report` dictionary as indented text."""
    lines = []
    source = report["camera_mount_source"]
    hand_eye = report.get("hand_eye") or {}
    resolution = hand_eye.get("resolution") or "unknown"
    verified = hand_eye.get("hand_eye_verified")
    tool_verified = hand_eye.get("tool_verified")
    lines.append(f"Camera mount source : {source} ({resolution})")
    lines.append(f"Calibration verified: hand_eye={verified} tool={tool_verified}")
    intrinsics = report["intrinsics"]
    lines.append(
        f"Intrinsics          : {intrinsics['width']}x{intrinsics['height']} "
        f"fx={intrinsics['fx']:.3f} fy={intrinsics['fy']:.3f} "
        f"cx={intrinsics['cx']:.3f} cy={intrinsics['cy']:.3f}"
    )
    if hand_eye:
        for key, label in (("T_tcp_camera_mm", "T_TCP<-camera (H)"), ("T_flange_tcp_mm", "T_flange<-TCP (F)")):
            lines.append(f"{label}:")
            for row in hand_eye[key]:
                lines.append("  " + " ".join(f"{value:12.6f}" for value in row))
        for key, label in (("hand_eye_metrics", "H"), ("tool_metrics", "F"), ("composed_metrics", "T_FC")):
            metrics = hand_eye[key]
            lines.append(
                f"{label:<3} rigidity: det={metrics['determinant']:.9f} "
                f"|RtR-I|F={metrics['orthonormality_error']:.3e} "
                f"rigid={metrics['rigid']}"
            )
        if hand_eye.get("projected"):
            original = hand_eye["hand_eye_input_metrics"]
            lines.append(
                f"Projected          : rotation correction={hand_eye['correction']:.3e}, "
                f"input det={original['determinant']:.9f}, "
                f"input |RtR-I|F={original['orthonormality_error']:.3e}"
            )
    lines.append("T_flange<-camera used by the model:")
    for row in report["T_flange_camera_mm"]:
        lines.append("  " + " ".join(f"{value:12.6f}" for value in row))
    pose = report["pose"]
    joints = " ".join(f"{value:8.3f}" for value in pose["joints_deg"])
    flange = " ".join(f"{value:9.2f}" for value in pose["flange_position_B_mm"])
    camera = " ".join(f"{value:9.2f}" for value in pose["camera_position_B_mm"])
    lines.append(f"Joints (deg)       : {joints}")
    lines.append(f"Flange in B (mm)   : {flange}")
    lines.append(f"Camera in B (mm)   : {camera}")
    if "base_declared" in report:
        base = report["base_declared"]
        lines.append(f"Model/controller base relation declared, verified={base['verified']}, applied={base['applied']}")
    if "controller" in report:
        controller = report["controller"]
        position = " ".join(f"{value:9.2f}" for value in controller["camera_position_base_mm"])
        lines.append("Controller TCP     : " + " ".join(f"{value:9.3f}" for value in controller["tcp_mm_deg"]))
        lines.append(f"Camera in base (mm): {position}")
        offset = report["diagnostic_offset_mm"]
        lines.append(f"Diagnostic offset  : {offset['distance']:.1f} mm (not a residual; frames unverified)")
    return "\n".join(lines)
