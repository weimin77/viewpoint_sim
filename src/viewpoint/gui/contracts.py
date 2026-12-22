"""Structural interfaces consumed by the GUI, independent of hardware services."""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

if TYPE_CHECKING:
    from collections.abc import Callable
    from threading import Event

    import mujoco
    import numpy as np
    from numpy.typing import ArrayLike, NDArray

    FloatArray = NDArray[np.float64]


class SimulationWorld(Protocol):
    model: mujoco.MjModel
    data: mujoco.MjData

    def set_q(self, q: ArrayLike) -> None: ...
    def close(self) -> None: ...


class RobotSettings(Protocol):
    def tcp_target(self, point: Point) -> FloatArray: ...

    host: str
    axes: str
    T_base_B: FloatArray
    T_F_tcp: FloatArray


class Robot(Protocol):
    settings: RobotSettings

    def read_joints(self) -> FloatArray: ...
    def read_flange(self) -> FloatArray: ...
    def move_and_wait(
        self, target: FloatArray, *, cancel: Event, on_joints: Callable[[FloatArray], None]
    ) -> FloatArray: ...


class Candidate(Protocol):
    T_BC_target: list[list[float]]


class Point(Protocol):
    id: str
    height_index: int
    candidate: Candidate
    pose: list[float]


class CloudScene(Protocol):
    camera: dict[str, object] | None
    xyz_mm: FloatArray
    colors: NDArray[np.uint8]
    rgb: NDArray[np.uint8] | None


class Projection(Protocol):
    @property
    def magnification(self) -> float: ...
    def project(self, xyz: FloatArray, size: tuple[int, int]) -> tuple[FloatArray, FloatArray]: ...
    def pan(self, delta: FloatArray, size: tuple[int, int]) -> None: ...
    def zoom(self, pixel: ArrayLike, factor: float, size: tuple[int, int]) -> None: ...


class Plane(Projection, Protocol):
    scale: float
    center: FloatArray

    def plane_at(self, pixel: ArrayLike, size: tuple[int, int]) -> FloatArray: ...


class Orbit(Projection, Protocol):
    orientation: FloatArray

    def rotate(self, delta: FloatArray) -> None: ...
    def vertical_drag(self, xyz: FloatArray, delta: FloatArray, size: tuple[int, int]) -> float: ...
