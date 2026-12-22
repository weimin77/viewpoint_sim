"""RoboFlow Cartesian execution and feedback through pymycobot.ElephantRobot."""

from __future__ import annotations

import json
import logging
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from time import monotonic, sleep
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial.transform import Rotation

from viewpoint.core.geometry import inv, pose_error_between
from viewpoint.planning import get_motion_points, load_config, matrix_to_euler_pose
from viewpoint.planning.config import mount_transform, rigid_transform

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator, Sequence
    from threading import Event
    from typing import Self

    from viewpoint.core.types import FloatArray, Record
    from viewpoint.planning.planner import MotionPoint
    from viewpoint.robot.protocols import RobotClient

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class MotionArrival:
    id: str
    height_index: int
    T_BF_actual: list[list[float]]
    T_BC_actual: list[list[float]]
    height_above_tray_m: float
    position_error_m: float
    rotation_error_deg: float


@dataclass
class Settings:
    host: str
    speed: int
    axes: str
    T_base_B: FloatArray
    T_F_tcp: FloatArray
    position_tolerance_mm: float = 2.0
    rotation_tolerance_deg: float = 0.5
    timeout_s: float = 30.0
    poll_interval_s: float = 0.2
    settle_s: float = 0.4

    @classmethod
    def load(cls, path: str | Path) -> Self:
        """File translations are millimeters. Internal transforms use meters."""
        return cls.from_mapping(json.loads(Path(path).read_text(encoding="utf-8")))

    @classmethod
    def from_mapping(cls, config: Record) -> Self:
        data = dict(config)
        for name in ("T_base_B", "T_F_tcp"):
            transform = rigid_transform(data.get(name), name).copy()
            transform[:3, 3] /= 1000
            data[name] = transform
        return cls(**data)

    def __post_init__(self) -> None:
        if not isinstance(self.host, str) or not self.host.strip():
            raise ValueError("Set the RoboFlow host in the robot configuration")
        if type(self.speed) is not int or not 0 < self.speed <= 2000:
            raise ValueError("Set a positive RoboFlow Cartesian speed, up to 2000")
        if not isinstance(self.axes, str):
            raise ValueError("Set the controller's Euler sequence in axes")
        matrix_to_euler_pose(np.eye(4), axes=self.axes, length_unit="mm", angle_unit="deg")
        self.T_base_B = rigid_transform(self.T_base_B, "T_base_B")
        self.T_F_tcp = rigid_transform(self.T_F_tcp, "T_F_tcp")
        for name in ("position_tolerance_mm", "rotation_tolerance_deg", "timeout_s", "poll_interval_s", "settle_s"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
        if self.settle_s >= self.timeout_s or self.poll_interval_s >= self.timeout_s:
            raise ValueError("Arrival polling and settle intervals must be shorter than timeout_s")

    def tcp_target(self, point: MotionPoint) -> FloatArray:
        flange = rigid_transform(point.candidate.T_BF_target, "T_BF_target")
        return self.T_base_B @ flange @ self.T_F_tcp


def select_points(points: list[MotionPoint], point_ids: Sequence[str] | None = None) -> list[MotionPoint]:
    """Use the requested order, preserving the planner order when unfiltered."""
    if not points:
        raise ValueError("The viewpoint planner returned no motion points")
    if point_ids is None:
        return points
    point_ids = list(point_ids)
    lookup = {point.id: point for point in points}
    if not point_ids or len(set(point_ids)) != len(point_ids):
        raise ValueError("Provide a nonempty list of distinct point IDs")
    unknown = [point_id for point_id in point_ids if point_id not in lookup]
    if unknown:
        raise ValueError(f"Unknown candidate IDs: {', '.join(unknown)}")
    return [lookup[point_id] for point_id in point_ids]


def _controller_pose_matrix(coords: FloatArray, axes: str) -> FloatArray:
    by_axis = dict(zip("xyz", coords[3:], strict=False))
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler(axes, [by_axis[axis] for axis in axes.lower()], degrees=True).as_matrix()
    matrix[:3, 3] = coords[:3] / 1000
    return matrix


class RoboFlow:
    def __init__(self, client: RobotClient, settings: Settings) -> None:
        self.client = client
        self.settings = settings

    def _command(self, command: str) -> str:
        reply = self.client.send_command(command)
        if not isinstance(reply, str) or not reply.strip():
            raise RuntimeError(f"Missing RoboFlow response to {command.split('(')[0]}")
        return reply.strip().lower()

    def _flag(self, command: str) -> bool:
        reply = self._command(command)
        if reply not in ("0", "1"):
            raise RuntimeError(f"Unexpected RoboFlow response to {command}: {reply}")
        return reply == "1"

    def _require_enabled(self) -> None:
        if not self._flag("state_check()"):
            raise RuntimeError("Pro 630 is not enabled in RoboFlow")

    def _read_tcp(self) -> FloatArray:
        coords = np.asarray(self.client.get_coords(), dtype=np.float64)
        if (
            coords.shape != (6,)
            or not np.isfinite(coords).all()
            or np.array_equal(coords, self.client.invalid_coords())
        ):
            raise RuntimeError("Invalid Cartesian feedback from the Pro 630")
        return _controller_pose_matrix(coords, self.settings.axes)

    def read_flange(self) -> FloatArray:
        """Read the stationary flange pose in workcell B."""
        if self._flag("check_running()"):
            raise RuntimeError("Wait until the Pro 630 has stopped")
        return inv(self.settings.T_base_B) @ self._read_tcp() @ inv(self.settings.T_F_tcp)

    def read_joints(self) -> FloatArray:
        angles = np.asarray(self.client.get_angles(), dtype=np.float64)
        if (
            angles.shape != (6,)
            or not np.isfinite(angles).all()
            or np.array_equal(angles, self.client.invalid_coords())
        ):
            raise RuntimeError("Invalid joint feedback from the Pro 630")
        return angles

    def _within_tolerance(self, target: FloatArray, actual: FloatArray) -> bool:
        position_m, rotation_deg = pose_error_between(target, actual)
        return (
            1000 * position_m <= self.settings.position_tolerance_mm
            and rotation_deg <= self.settings.rotation_tolerance_deg
        )

    def _wait_for_arrival(
        self, target: FloatArray, deadline: float, cancel: Event | None, on_joints: Callable[[FloatArray], None] | None
    ) -> FloatArray:
        cfg = self.settings
        stable_since = None
        while monotonic() < deadline:
            if cancel is not None and cancel.is_set():
                raise InterruptedError("Robot motion cancelled")
            self._require_enabled()
            if on_joints is not None:
                on_joints(self.read_joints())
            if self._flag("check_running()"):
                stable_since = None
            else:
                actual = self._read_tcp()
                now = monotonic()
                if now >= deadline:
                    break
                if self._within_tolerance(target, actual):
                    if stable_since is None:
                        stable_since = now
                    elif now - stable_since >= cfg.settle_s:
                        reply = self._command("wait_command_done()")
                        if reply not in ("0", "[0]", "ok", "[ok]"):
                            raise RuntimeError(f"RoboFlow did not confirm motion completion: {reply}")
                        actual = self._read_tcp()
                        if not self._within_tolerance(target, actual):
                            raise RuntimeError("Final Cartesian feedback is outside the arrival tolerance")
                        if monotonic() < deadline:
                            return actual
                        break
                else:
                    stable_since = None
            sleep(max(0.0, min(cfg.poll_interval_s, deadline - monotonic())))
        raise TimeoutError("Pro 630 did not settle at the requested Cartesian pose")

    def move_and_wait(
        self, target: FloatArray, *, cancel: Event | None = None, on_joints: Callable[[FloatArray], None] | None = None
    ) -> FloatArray:
        """Send a controller Base-to-TCP goal, then return verified feedback."""
        self._require_enabled()
        if self._flag("check_running()"):
            raise RuntimeError("Pro 630 is already moving")
        self._read_tcp()

        cfg = self.settings
        coords = matrix_to_euler_pose(target, axes=cfg.axes, length_unit="mm", angle_unit="deg")
        args = ",".join(f"{value:.3f}" for value in coords)
        if cancel is not None and cancel.is_set():
            raise InterruptedError("Robot motion cancelled")
        deadline = monotonic() + cfg.timeout_s
        try:
            # ElephantRobot.write_coords discards the set_coords reply.
            reply = self._command(f"set_coords({args},{cfg.speed})")
            if reply not in ("[ok]", "ok"):
                raise RuntimeError(f"RoboFlow rejected the Cartesian target: {reply}")
            return self._wait_for_arrival(target, deadline, cancel, on_joints)
        except (Exception, KeyboardInterrupt) as error:
            try:
                if self._command("task_stop()") not in ("[ok]", "ok"):
                    raise RuntimeError("RoboFlow did not acknowledge task_stop")
            except Exception as stop_error:
                error.add_note(f"Could not confirm task_stop: {stop_error}")
            raise


@contextmanager
def connect_robot(
    settings: Settings, client_factory: Callable[[str, int], RobotClient] | None = None
) -> Iterator[RoboFlow]:
    if client_factory is None:
        from pymycobot import ElephantRobot

        client_factory = ElephantRobot
    client = client_factory(settings.host, 5001)
    try:
        if not client.start_client():
            raise RuntimeError(f"Could not connect to RoboFlow at {settings.host}:5001")
        yield RoboFlow(client, settings)
    finally:
        client.stop_client()


def execute_connected(
    driver: RoboFlow,
    points: list[MotionPoint],
    cfg: Record,
    *,
    on_capture: Callable[[MotionArrival], object] | None = None,
    cancel: Event | None = None,
    on_joints: Callable[[FloatArray], None] | None = None,
) -> list[MotionArrival]:
    settings = driver.settings
    T_FC = mount_transform(cfg)
    tray_z = cfg["roi"]["tray_z_B_m"]
    T_B_base, T_tcp_F = inv(settings.T_base_B), inv(settings.T_F_tcp)
    arrivals = []
    for point in select_points(points):
        logger.info("Moving to %s (height layer %d)", point.id, point.height_index)
        try:
            actual = driver.move_and_wait(settings.tcp_target(point), cancel=cancel, on_joints=on_joints)
            if cancel is not None and cancel.is_set():
                raise InterruptedError("Acquisition cancelled")
        except (Exception, KeyboardInterrupt) as error:
            error.add_note(f"Candidate: {point.id}")
            raise
        flange_actual = T_B_base @ actual @ T_tcp_F
        camera_actual = flange_actual @ T_FC
        position_error, rotation_error = pose_error_between(np.asarray(point.candidate.T_BC_target), camera_actual)
        arrival = MotionArrival(
            id=point.id,
            height_index=point.height_index,
            T_BF_actual=flange_actual.tolist(),
            T_BC_actual=camera_actual.tolist(),
            height_above_tray_m=float(camera_actual[2, 3] - tray_z),
            position_error_m=position_error,
            rotation_error_deg=rotation_error,
        )
        if on_capture is not None:
            on_capture(arrival)
        arrivals.append(arrival)
    if cancel is not None and cancel.is_set():
        raise InterruptedError("Acquisition cancelled")
    return arrivals


def execute_points(
    settings: Settings,
    points: list[MotionPoint],
    *,
    on_capture: Callable[[MotionArrival], object] | None = None,
    client_factory: Callable[[str, int], RobotClient] | None = None,
) -> list[MotionArrival]:
    """Move in list order and call on_capture(arrival) at every settled goal."""
    points = select_points(points)
    cfg = load_config()
    with connect_robot(settings, client_factory) as driver:
        return execute_connected(driver, points, cfg, on_capture=on_capture)


def run_motion(
    robot_config: str | Path,
    *,
    point_ids: Sequence[str] | None = None,
    on_capture: Callable[[MotionArrival], object] | None = None,
) -> list[MotionArrival]:
    """Read the packaged viewpoint plan and execute the requested points."""
    points = select_points(get_motion_points(), point_ids)
    return execute_points(Settings.load(robot_config), points, on_capture=on_capture)
