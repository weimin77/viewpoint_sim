"""Pure planning and filtering API. The caller owns acquisition and batch state."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from operator import index
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Iterator, Sequence

    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray, Record, SamplingConfig


@dataclass(frozen=True)
class PoseCheck:
    accepted: bool
    reason: str | None
    geometry: Record


@dataclass(frozen=True)
class Candidate:
    id: str
    height_index: int
    base_height_above_tray_m: float
    z_jitter_m: float
    T_BC_target: list[list[float]]
    T_BF_target: list[list[float]]
    precheck: PoseCheck


@dataclass(frozen=True)
class MotionPoint:
    candidate: Candidate
    pose: list[float]

    @property
    def id(self) -> str:
        return self.candidate.id

    @property
    def height_index(self) -> int:
        return self.candidate.height_index


@dataclass(frozen=True)
class Arrival:
    id: str
    height_index: int
    T_BC_actual: list[list[float]]
    height_above_tray_m: float
    position_error_m: float
    rotation_error_deg: float
    check: PoseCheck


def _json_metrics(value: object) -> object:
    # Projections on the camera plane may contain nonfinite pixels.
    if isinstance(value, dict):
        return {key: _json_metrics(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_json_metrics(item) for item in value]
    if isinstance(value, float) and not isfinite(value):
        return None
    return value


class ViewpointPlanner:
    def __init__(self, config: Record) -> None:
        from viewpoint.core.geometry import inv

        from .config import mount_transform, validate_config

        self._cfg = validate_config(config)
        self._sampling: SamplingConfig = self._cfg["sampling"]
        self._mount = mount_transform(self._cfg)
        self._inverse_mount = inv(self._mount)
        self._seed = index(self._cfg["seed"])
        if self._seed < 0:
            raise ValueError("seed must be nonnegative")

    @property
    def height_count(self) -> int:
        return len(self._sampling["heights_above_tray_m"])

    def _height_index(self, height_index: int) -> int:
        layer = index(height_index)
        if not 0 <= layer < self.height_count:
            raise ValueError("height_index is outside the configured layers")
        return layer

    def _check_geometry(self, pose: FloatArray, height_index: int) -> PoseCheck:
        from .feasibility import check_detailed

        metrics, reason = check_detailed(self._cfg, pose, height_index)
        return PoseCheck(reason is None, reason, {k: _json_metrics(v) for k, v in metrics.items()})

    def evaluate_pose(self, T_BC: ArrayLike, height_index: int) -> PoseCheck:
        """Check geometry of an arbitrary camera pose (including saved records)."""
        from .config import rigid_transform

        pose = rigid_transform(T_BC, "T_BC")
        return self._check_geometry(pose, self._height_index(height_index))

    def iter_candidates(self, height_index: int) -> Iterator[Candidate]:
        """Yield every sampled candidate, including geometry rejections, in order."""
        import numpy as np

        from .pose_generation import candidate_pose

        layer = self._height_index(height_index)
        # Independent sequences let the caller run or resume layers in any order.
        seed = np.random.SeedSequence([self._seed, layer])
        xy_seed, _, _, z_seed = seed.spawn(4)
        xy_rng = np.random.default_rng(xy_seed)
        z_rng = np.random.default_rng(z_seed)
        attempts = self._sampling["max_attempts_per_height"]
        for attempt in range(1, attempts + 1):
            _, target, height, jitter = candidate_pose(self._cfg, layer, xy_rng, z_rng)
            yield Candidate(
                id=f"h{layer:02d}_c{attempt:04d}",
                height_index=layer,
                base_height_above_tray_m=height,
                z_jitter_m=jitter,
                T_BC_target=target.tolist(),
                T_BF_target=(target @ self._inverse_mount).tolist(),
                precheck=self._check_geometry(target, layer),
            )

    def evaluate_arrival(
        self,
        candidate: Candidate,
        *,
        T_BC_actual: ArrayLike | None = None,
        T_BF_actual: ArrayLike | None = None,
        accepted_views: Sequence[Arrival] = (),
    ) -> Arrival:
        """Check the measured pose for this candidate against committed views.

        Pass exactly one measured transform. Keep an arrival in accepted_views
        only once the associated capture has been accepted by the caller.
        """
        from viewpoint.core.geometry import pose_error_between

        from .config import rigid_transform

        if (T_BC_actual is None) == (T_BF_actual is None):
            raise ValueError("Provide exactly one of T_BC_actual or T_BF_actual")
        if T_BC_actual is None:
            actual = rigid_transform(T_BF_actual, "T_BF_actual") @ self._mount
        else:
            actual = rigid_transform(T_BC_actual, "T_BC_actual")
        layer = self._height_index(candidate.height_index)
        target = rigid_transform(candidate.T_BC_target, "T_BC_target")
        position_error, rotation_error = pose_error_between(target, actual)

        check = self._check_geometry(actual, layer)
        if check.accepted:
            reason = self._arrival_reason(candidate, actual, position_error, rotation_error, accepted_views)
            if reason:
                check = PoseCheck(False, reason, check.geometry)
        return Arrival(
            id=candidate.id,
            height_index=layer,
            T_BC_actual=actual.tolist(),
            height_above_tray_m=float(actual[2, 3] - self._cfg["roi"]["tray_z_B_m"]),
            position_error_m=position_error,
            rotation_error_deg=rotation_error,
            check=check,
        )

    def _arrival_reason(
        self,
        candidate: Candidate,
        actual: FloatArray,
        position_error: float,
        rotation_error: float,
        views: Sequence[Arrival],
    ) -> str | None:
        import numpy as np

        from .diversity import duplicate_reason

        limits = self._cfg["arrival"]
        position_limit = limits["max_position_error_m"]
        rotation_limit = limits["max_rotation_error_deg"]
        if (position_limit is not None and position_error > position_limit) or (
            rotation_limit is not None and rotation_error > rotation_limit
        ):
            return "arrived_pose_out_of_tolerance"
        height_axes, all_axes = [], []
        for view in views:
            if view.check.accepted:
                if view.id == candidate.id:
                    return "duplicate_candidate"
                axis = np.asarray(view.T_BC_actual)[:3, 2]
                all_axes.append(axis)
                if view.height_index == candidate.height_index:
                    height_axes.append(axis)
        return duplicate_reason(self._cfg, actual[:3, 2], height_axes, all_axes)


def get_motion_points() -> list[MotionPoint]:
    """Batch geometrically eligible flange targets in layer and sampling order.

    Load config.json from this package and visit every configured layer.
    Each layer contributes at most target_per_height points. Candidates pass
    optical-axis separation before conversion using motion_output settings.
    """
    from .config import load_config

    return motion_points_from_config(load_config())


def motion_points_from_config(cfg: Record, *, counts: Sequence[int] | None = None) -> list[MotionPoint]:
    """Plan with in-memory workcell settings and optional per-layer counts."""
    import numpy as np

    from .diversity import duplicate_reason
    from .motion_interface import matrix_to_euler_pose

    planner = ViewpointPlanner(cfg)
    cfg = planner._cfg
    output = cfg["motion_output"]
    axes = output["axes"]
    length_unit = output["length_unit"]
    angle_unit = output["angle_unit"]
    if counts is None:
        counts = [planner._sampling["target_per_height"]] * planner.height_count
    if len(counts) != planner.height_count or any(type(count) is not int or count < 1 for count in counts):
        raise ValueError("Provide one positive integer target count per height")
    points: list[MotionPoint] = []
    all_axes: list[FloatArray] = []

    for layer, target_count in enumerate(counts):
        height_axes: list[FloatArray] = []
        for candidate in planner.iter_candidates(layer):
            if not candidate.precheck.accepted:
                continue
            axis = np.asarray(candidate.T_BC_target)[:3, 2]
            if duplicate_reason(cfg, axis, height_axes, all_axes):
                continue
            pose = matrix_to_euler_pose(
                candidate.T_BF_target, axes=axes, length_unit=length_unit, angle_unit=angle_unit
            )
            points.append(MotionPoint(candidate, pose))
            height_axes.append(axis)
            all_axes.append(axis)
            if len(height_axes) == target_count:
                break
    return points
