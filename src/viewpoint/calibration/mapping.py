"""Identify joint signs, controller base and tool offset from static poses.

The controller reports joint angles ``q_ctrl`` and a TCP pose in its own base
frame; the URDF gives a flange pose in the workcell frame. For a candidate sign
vector ``s`` the two are related by

    T_ctrl_tcp = T_ctrl<-model_base @ T_model_base<-flange(s * q_ctrl) @ T_flange<-TCP

so ``T_ctrl<-model_base`` (6 dof) and ``T_flange<-TCP`` (6 dof) are fitted for
each sign vector. The residual ranks the signs; a correct sign choice leaves a
fraction of a millimetre, a wrong one leaves centimetres to metres.

Pure NumPy/SciPy: no robot connection and no motion command.
"""

from __future__ import annotations

import itertools
import math
from typing import TYPE_CHECKING

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from viewpoint.calibration import euler_zyx_matrix

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray, Record
    from viewpoint.simulation.kinematics import Kinematics

ROTATION_WEIGHT_MM_PER_DEG = 5.0


def tcp_matrix(pose_mm_deg: ArrayLike) -> FloatArray:
    """Controller TCP pose ``[x, y, z, rx, ry, rz]`` (mm, deg) as a 4x4 in metres."""
    matrix = euler_zyx_matrix(pose_mm_deg)
    matrix[:3, 3] /= 1000.0
    return matrix


def pose_errors(predicted: FloatArray, actual: FloatArray) -> tuple[float, float]:
    """Position error in millimetres and rotation error in degrees."""
    position = float(np.linalg.norm(predicted[:3, 3] - actual[:3, 3]) * 1000.0)
    trace = float(np.trace(actual[:3, :3].T @ predicted[:3, :3]))
    rotation = float(np.degrees(np.arccos(np.clip((trace - 1.0) / 2.0, -1.0, 1.0))))
    return position, rotation


def kabsch(points_from: FloatArray, points_to: FloatArray) -> tuple[FloatArray, FloatArray]:
    """Least-squares rigid transform mapping ``points_from`` onto ``points_to``."""
    source = np.asarray(points_from, dtype=np.float64)
    target = np.asarray(points_to, dtype=np.float64)
    source_center, target_center = source.mean(axis=0), target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt = vt.copy()
        vt[-1] *= -1
        rotation = vt.T @ u.T
    return rotation, target_center - rotation @ source_center


def _matrix_from_params(
    base_vector: FloatArray, base_translation: FloatArray, tool_vector: FloatArray, tool_translation: FloatArray
) -> tuple[FloatArray, FloatArray]:
    base = np.eye(4)
    base[:3, :3] = Rotation.from_rotvec(base_vector).as_matrix()
    base[:3, 3] = np.asarray(base_translation, dtype=np.float64) / 1000.0
    tool = np.eye(4)
    tool[:3, :3] = Rotation.from_rotvec(tool_vector).as_matrix()
    tool[:3, 3] = np.asarray(tool_translation, dtype=np.float64) / 1000.0
    return base, tool


def _average_rotation(matrices: Sequence[FloatArray]) -> FloatArray:
    """Project the mean of several rotations back onto SO(3)."""
    u, _, vt = np.linalg.svd(np.sum(matrices, axis=0))
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u = u.copy()
        u[:, -1] *= -1
        rotation = u @ vt
    return np.asarray(rotation, dtype=np.float64)


def _orientation_initial(
    model_rotations: Sequence[FloatArray], ctrl_rotations: Sequence[FloatArray], seed: int = 0
) -> tuple[FloatArray, FloatArray]:
    """Solve ``C_i = B @ M_i @ F`` for the rotations by multistart least squares.

    Relative rotations ``C_i^T C_j = F^T (M_i^T M_j) F`` depend only on the tool
    rotation, so F is solved first and the base follows from any pose. A plain
    Kabsch or single-start fit falls into local minima on this data.
    """
    count = len(model_rotations)
    pairs = [(i, j) for i in range(count) for j in range(i + 1, count)]
    relative_model = [model_rotations[i].T @ model_rotations[j] for i, j in pairs]
    relative_ctrl = [ctrl_rotations[i].T @ ctrl_rotations[j] for i, j in pairs]

    def residual(vector: FloatArray) -> FloatArray:
        tool = Rotation.from_rotvec(vector).as_matrix()
        values = []
        for model, ctrl in zip(relative_model, relative_ctrl, strict=False):
            error = ctrl.T @ (tool.T @ model @ tool) - np.eye(3)
            values.extend(error.ravel())
        return np.asarray(values)

    rng = np.random.default_rng(seed)
    starts = [np.zeros(3)] + [rng.normal(scale=1.5, size=3) for _ in range(11)]
    best = None
    for start in starts:
        result = least_squares(residual, start, method="lm", max_nfev=200)
        cost = float(np.sum(np.asarray(result.fun) ** 2))
        if best is None or cost < best[0]:
            best = (cost, result.x)
    if best is None:
        raise ValueError("No orientation estimates")
    tool = Rotation.from_rotvec(best[1]).as_matrix()
    base = _average_rotation([ctrl_rotations[i] @ tool.T @ model_rotations[i].T for i in range(count)])
    return base, tool


def _translation_initial(
    base: FloatArray, model_poses: Sequence[FloatArray], ctrl_poses: Sequence[FloatArray], tool: FloatArray
) -> tuple[FloatArray, FloatArray]:
    """Linear least squares for the base and tool translations.

    ``c_i = base (p_i + R_i f) + b`` is linear in ``(f, b)`` once the rotations
    are known, so no optimiser is needed for this step.
    """
    blocks, targets = [], []
    for model, ctrl in zip(model_poses, ctrl_poses, strict=False):
        blocks.append(np.hstack([base @ model[:3, :3], np.eye(3)]))
        targets.append(ctrl[:3, 3] - base @ model[:3, 3])
    solution, *_ = np.linalg.lstsq(np.vstack(blocks), np.hstack(targets), rcond=None)
    return solution[:3], solution[3:]


def fit_robot_frame(
    kinematics: Kinematics,
    joints_deg: ArrayLike,
    tcp_poses: Sequence[FloatArray],
    signs: ArrayLike,
    offsets_deg: ArrayLike | None = None,
    initial: Record | None = None,
) -> Record:
    """Fit controller-base and flange-to-TCP transforms for one sign vector."""
    joints = np.asarray(joints_deg, dtype=np.float64)
    signs = np.asarray(signs, dtype=np.float64)
    offsets = np.zeros(6) if offsets_deg is None else np.asarray(offsets_deg, dtype=np.float64)
    if joints.shape != (len(tcp_poses), 6) or signs.shape != (6,) or offsets.shape != (6,):
        raise ValueError("Expected N x 6 joint rows, six signs and six offsets")
    poses = [np.asarray(pose, dtype=np.float64) for pose in tcp_poses]
    if any(pose.shape != (4, 4) for pose in poses):
        raise ValueError("TCP poses must be 4x4 matrices")
    # The model poses depend only on the candidate signs, so evaluate forward
    # kinematics once per pose instead of once per optimiser iteration.
    model_poses = [kinematics.fk(np.radians(signs * row + offsets)) for row in joints]

    def predicted_poses(params: FloatArray) -> list[FloatArray]:
        base, tool = _matrix_from_params(params[:3], params[3:6], params[6:9], params[9:12])
        return [base @ model @ tool for model in model_poses]

    if initial is None:
        base, tool = _orientation_initial([pose[:3, :3] for pose in model_poses], [pose[:3, :3] for pose in poses])
        tool_translation, base_translation = _translation_initial(base, model_poses, poses, tool)
        initial = np.r_[
            Rotation.from_matrix(base).as_rotvec(),
            base_translation * 1000.0,
            Rotation.from_matrix(tool).as_rotvec(),
            tool_translation * 1000.0,
        ]

    def residual(params: FloatArray) -> FloatArray:
        values = []
        for predicted, actual in zip(predicted_poses(params), poses, strict=False):
            position, rotation = pose_errors(predicted, actual)
            values.extend([position, position, position])
            values.extend([rotation * ROTATION_WEIGHT_MM_PER_DEG] * 3)
        return np.asarray(values)

    result = least_squares(
        residual, np.asarray(initial, dtype=np.float64), method="lm", xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=400
    )
    base, tool = _matrix_from_params(result.x[:3], result.x[3:6], result.x[6:9], result.x[9:12])
    per_pose = []
    for predicted, actual in zip(predicted_poses(result.x), poses, strict=False):
        position, rotation = pose_errors(predicted, actual)
        per_pose.append({"position_mm": position, "rotation_deg": rotation})
    position_rms = float(np.sqrt(np.mean([item["position_mm"] ** 2 for item in per_pose])))
    rotation_rms = float(np.sqrt(np.mean([item["rotation_deg"] ** 2 for item in per_pose])))
    return {
        "signs": [int(value) for value in signs],
        "offsets_deg": [float(value) for value in offsets],
        "T_ctrl_model_base": base.tolist(),
        "T_flange_tcp": tool.tolist(),
        "position_rms_mm": position_rms,
        "rotation_rms_deg": rotation_rms,
        "score": float(math.hypot(position_rms, rotation_rms * ROTATION_WEIGHT_MM_PER_DEG)),
        "per_pose": per_pose,
        "params": [float(value) for value in result.x],
        "cost": float(result.cost),
    }


def relative_rotation_error(
    kinematics: Kinematics,
    joints_deg: ArrayLike,
    tcp_poses: Sequence[FloatArray],
    signs: ArrayLike,
    offsets_deg: ArrayLike | None = None,
) -> float:
    """RMS difference of the relative-rotation angles between model and controller.

    The angle of ``C_i^T C_j`` is invariant under the unknown base and tool
    rotations, so this cheap score ranks sign hypotheses without any fitting.
    """
    joints = np.asarray(joints_deg, dtype=np.float64)
    signs = np.asarray(signs, dtype=np.float64)
    offsets = np.zeros(6) if offsets_deg is None else np.asarray(offsets_deg, dtype=np.float64)
    model = [kinematics.fk(np.radians(signs * row + offsets))[:3, :3] for row in joints]
    ctrl = [np.asarray(pose, dtype=np.float64)[:3, :3] for pose in tcp_poses]
    errors = []
    for i in range(len(model)):
        for j in range(i + 1, len(model)):
            model_angle = np.degrees(Rotation.from_matrix(model[i].T @ model[j]).magnitude())
            ctrl_angle = np.degrees(Rotation.from_matrix(ctrl[i].T @ ctrl[j]).magnitude())
            errors.append(model_angle - ctrl_angle)
    return float(np.sqrt(np.mean(np.square(errors))))


def search_joint_signs(
    kinematics: Kinematics,
    joints_deg: ArrayLike,
    tcp_poses: Sequence[FloatArray],
    offsets_deg: ArrayLike | None = None,
    finalists: int = 6,
) -> list[Record]:
    """Rank joint sign hypotheses: cheap invariant first, full fit for the best few."""
    scored = []
    for hypothesis in itertools.product((1.0, -1.0), repeat=6):
        vector = np.asarray(hypothesis)
        scored.append((relative_rotation_error(kinematics, joints_deg, tcp_poses, vector, offsets_deg), vector))
    scored.sort(key=lambda item: item[0])
    results = []
    for invariant_error, signs in scored[: max(1, finalists)]:
        result = fit_robot_frame(kinematics, joints_deg, tcp_poses, signs, offsets_deg)
        result["relative_rotation_error_deg"] = invariant_error
        results.append(result)
    results.sort(key=lambda item: item["score"])
    return results


def refine_joint_offsets(
    kinematics: Kinematics,
    joints_deg: ArrayLike,
    tcp_poses: Sequence[FloatArray],
    signs: ArrayLike,
    offsets_deg: ArrayLike | None = None,
) -> Record:
    """Re-fit with six free joint offsets, starting from the rigid solution.

    Only a diagnostic: with few poses the offsets can absorb other errors, so a
    large drop means "something else is missing", not "the offsets are known".
    """
    base_result = fit_robot_frame(kinematics, joints_deg, tcp_poses, signs, offsets_deg)
    joints = np.asarray(joints_deg, dtype=np.float64)
    signs = np.asarray(signs, dtype=np.float64)
    poses = [np.asarray(pose, dtype=np.float64) for pose in tcp_poses]
    initial = np.r_[
        base_result["params"], np.zeros(6) if offsets_deg is None else np.asarray(offsets_deg, dtype=np.float64)
    ]

    def residual(params: FloatArray) -> FloatArray:
        base, tool = _matrix_from_params(params[:3], params[3:6], params[6:9], params[9:12])
        offsets = params[12:18]
        values = []
        for row, actual in zip(joints, poses, strict=False):
            model = kinematics.fk(np.radians(signs * row + offsets))
            position, rotation = pose_errors(base @ model @ tool, actual)
            values.extend([position, position, position])
            values.extend([rotation * ROTATION_WEIGHT_MM_PER_DEG] * 3)
        return np.asarray(values)

    result = least_squares(residual, initial, method="lm", xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=600)
    base, tool = _matrix_from_params(result.x[:3], result.x[3:6], result.x[6:9], result.x[9:12])
    offsets = result.x[12:18]
    per_pose, predicted_all = [], []
    for row, actual in zip(joints, poses, strict=False):
        predicted = base @ kinematics.fk(np.radians(signs * row + offsets)) @ tool
        predicted_all.append(predicted)
        position, rotation = pose_errors(predicted, actual)
        per_pose.append({"position_mm": position, "rotation_deg": rotation})
    position_rms = float(np.sqrt(np.mean([item["position_mm"] ** 2 for item in per_pose])))
    rotation_rms = float(np.sqrt(np.mean([item["rotation_deg"] ** 2 for item in per_pose])))
    return {
        "signs": [int(value) for value in signs],
        "offsets_deg": [float(value) for value in offsets],
        "T_ctrl_model_base": base.tolist(),
        "T_flange_tcp": tool.tolist(),
        "position_rms_mm": position_rms,
        "rotation_rms_deg": rotation_rms,
        "score": float(math.hypot(position_rms, rotation_rms * ROTATION_WEIGHT_MM_PER_DEG)),
        "per_pose": per_pose,
        "params": [float(value) for value in result.x],
        "cost": float(result.cost),
    }


def summarize(results: list[Record], top: int = 5) -> list[Record]:
    """Compact ranking rows for printing."""
    rows = []
    for item in results[:top]:
        rows.append(
            {
                "signs": "".join("+" if value > 0 else "-" for value in item["signs"]),
                "position_rms_mm": round(item["position_rms_mm"], 3),
                "rotation_rms_deg": round(item["rotation_rms_deg"], 3),
                "score": round(item["score"], 3),
            }
        )
    return rows
