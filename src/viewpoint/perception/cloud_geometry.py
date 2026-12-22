"""Projection, viewport navigation and ROI geometry in workcell millimeters."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial.transform import Rotation

if TYPE_CHECKING:
    from collections.abc import Iterator
    from typing import Self

    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray

MIN_Z_SPAN_MM = 0.001


@dataclass
class OrthographicView:
    axis: int
    center: FloatArray
    scale: float
    fit_scale: float

    @classmethod
    def fit(cls, axis: int, low: FloatArray, high: FloatArray, size: tuple[int, int]) -> Self:
        axes = [0, axis]
        extent = np.maximum(high[axes] - low[axes], 1.0)
        scale = min(np.maximum(np.asarray(size) - 64, 1.0) / extent)
        return cls(axis, (low[axes] + high[axes]) / 2, scale, scale)

    def project(self, xyz: FloatArray, size: tuple[int, int]) -> tuple[FloatArray, FloatArray]:
        pixels = (xyz[:, [0, self.axis]] - self.center) * [self.scale, -self.scale] + np.asarray(size) / 2
        return pixels, -xyz[:, 3 - self.axis]

    def plane_at(self, pixel: ArrayLike, size: tuple[int, int]) -> FloatArray:
        return np.asarray(
            (np.asarray(pixel) - np.asarray(size) / 2) / [self.scale, -self.scale] + self.center, dtype=np.float64
        )

    def pan(self, delta: FloatArray, _size: tuple[int, int]) -> None:
        self.center -= np.asarray(delta) / [self.scale, -self.scale]

    def zoom(self, pixel: ArrayLike, factor: float, size: tuple[int, int]) -> None:
        anchor = self.plane_at(pixel, size)
        self.scale = np.clip(self.scale * factor, self.fit_scale / 32, self.fit_scale * 128)
        self.center += anchor - self.plane_at(pixel, size)

    @property
    def magnification(self) -> float:
        return self.scale / self.fit_scale


@dataclass
class OrbitView:
    target: FloatArray
    distance: float
    fit_distance: float
    orientation: FloatArray

    @classmethod
    def fit(
        cls, low: FloatArray, high: FloatArray, size: tuple[int, int], *, orientation: FloatArray | None = None
    ) -> Self:
        radius = max(0.5, np.linalg.norm(high - low) / 2)
        half_angle = np.arctan(min(size) * 0.43 / cls.focal_length(size))
        distance = radius / np.sin(half_angle)
        if orientation is None:
            yaw, pitch = np.deg2rad([-38.0, 33.0])
            s, c = np.sin(yaw), np.cos(yaw)
            sp, cp = np.sin(pitch), np.cos(pitch)
            orientation = np.array([[-s, c, 0], [-sp * c, -sp * s, cp], [cp * c, cp * s, sp]])
        return cls((low + high) / 2, distance, distance, orientation.copy())

    @staticmethod
    def focal_length(size: tuple[int, int]) -> float:
        return float(size[1] / (2 * np.tan(np.deg2rad(22.5))))

    def project(self, xyz: FloatArray, size: tuple[int, int]) -> tuple[FloatArray, FloatArray]:
        camera = (xyz - self.target) @ self.orientation.T
        depth = self.distance - camera[:, 2]
        valid = depth > max(1e-6, self.distance * 1e-4)
        projected = np.full((len(xyz), 2), np.nan)
        projected[valid] = (
            camera[valid, :2] / depth[valid, None] * [self.focal_length(size), -self.focal_length(size)]
            + np.asarray(size) / 2
        )
        return projected, depth

    def rotate(self, delta: FloatArray) -> None:
        dx, dy = delta
        local = Rotation.from_rotvec(np.deg2rad(0.38 * np.array([dy, dx, 0.0]))).as_matrix()
        self.orientation = local @ self.orientation

    def vertical_drag(self, xyz: FloatArray, delta: FloatArray, size: tuple[int, int]) -> float:
        """Resolve a pixel drag to a displacement along the workcell Z axis."""
        pixel, depth = self.project(np.asarray([xyz]), size)
        base, distance = pixel[0] - np.asarray(size) / 2, depth[0]
        z_right, z_up, z_near = self.orientation[:, 2]
        focal = self.focal_length(size)
        pixels_per_mm = focal / distance
        direction = (focal * np.array([z_right, -z_up]) + z_near * base) / distance
        length = np.linalg.norm(direction)
        if length < 0.12 * pixels_per_mm or (abs(delta[1]) > abs(delta[0]) and abs(direction[1]) < 0.3 * length):
            # Keep vertical mouse movement usable when the Z axis is foreshortened
            # or projects almost horizontally.
            height = -delta[1] / pixels_per_mm
        else:
            linear = np.dot(delta, direction) / np.dot(direction, direction)
            denominator = 1 + linear * z_near / distance
            if denominator <= 0.05:
                return float(linear)
            height = linear / denominator
        if distance - height * z_near < 0.05 * distance:
            height = 0.95 * distance / z_near
        return float(height)

    def pan(self, delta: FloatArray, size: tuple[int, int]) -> None:
        x, y = delta
        right, up, _ = self.orientation
        self.target += (-x * right + y * up) * (self.distance / self.focal_length(size))

    def zoom(self, pixel: FloatArray, factor: float, size: tuple[int, int]) -> None:
        new_distance = float(np.clip(self.distance / factor, self.fit_distance / 80, self.fit_distance * 48))
        right, up, _ = self.orientation
        x, y = (np.asarray(pixel) - np.asarray(size) / 2) / self.focal_length(size)
        # Move along the cursor ray so any visible point under it stays at that pixel.
        self.target += (self.distance - new_distance) * (x * right - y * up)
        self.distance = new_distance

    @property
    def magnification(self) -> float:
        return self.fit_distance / self.distance


def rectangle_corners(bounds: FloatArray) -> FloatArray:
    (left, bottom), (right, top) = bounds
    return np.array([[left, bottom], [right, bottom], [right, top], [left, top]])


def box_handles(bounds: FloatArray) -> Iterator[tuple[tuple[int, int], list[float]]]:
    """Return corner, edge and translation handles for a projected 2D box."""
    middle = bounds.mean(axis=0)
    for x, y in ((-1, -1), (0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (0, 0)):
        xy = [bounds[0 if sign < 0 else 1, axis] if sign else middle[axis] for axis, sign in enumerate((x, y))]
        yield (x, y), xy


def resize_bounds(bounds: FloatArray, handle: tuple[int, int], delta: FloatArray) -> FloatArray:
    if handle == (0, 0):
        return bounds + delta
    result = bounds.copy()
    for axis, sign in enumerate(handle):
        span = min(1.0, bounds[1, axis] - bounds[0, axis])
        if sign < 0:
            result[0, axis] = min(bounds[0, axis] + delta[axis], bounds[1, axis] - span)
        elif sign > 0:
            result[1, axis] = max(bounds[1, axis] + delta[axis], bounds[0, axis] + span)
    return result


def estimate_food_height(z: FloatArray, tray_z: float | None) -> tuple[float, float] | None:
    if not len(z):
        return None
    if tray_z is None:
        return tuple(np.percentile(z, [5, 95]))
    clearance = np.clip(0.02 * np.ptp(z), MIN_Z_SPAN_MM, 1.0)
    above_tray = z[z > tray_z + clearance]
    if not len(above_tray):
        return None
    return tray_z, float(np.percentile(above_tray, 99))


def is_convex_quad(xy: FloatArray) -> bool:
    edges = np.roll(xy, -1, axis=0) - xy
    following = np.roll(edges, -1, axis=0)
    return bool(np.all(edges[:, 0] * following[:, 1] - edges[:, 1] * following[:, 0] > 0))


def ordered_tray_corners(points: FloatArray) -> FloatArray:
    xy = np.asarray(points, dtype=float)
    if xy.shape != (4, 2) or not np.isfinite(xy).all():
        raise ValueError("Select the four tray corners")
    offset = xy - xy.mean(axis=0)
    result = xy[np.argsort(np.arctan2(offset[:, 1], offset[:, 0]))]
    if not is_convex_quad(result):
        raise ValueError("Select four distinct tray corners in a convex outline")
    return np.asarray(result, dtype=np.float64)
