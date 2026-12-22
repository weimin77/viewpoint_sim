"""Meters, radians, column vectors. T_AB maps coordinates from B into A.

Optical axes: +X right, +Y down, +Z forward. Pinhole images are undistorted.
"""

from __future__ import annotations

from itertools import product
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial.transform import Rotation

if TYPE_CHECKING:
    from collections.abc import Iterable, Sequence

    from numpy.typing import ArrayLike

    from viewpoint.core.types import FloatArray, Record


def transform(xyz: ArrayLike = (0, 0, 0), rpy: ArrayLike = (0, 0, 0)) -> FloatArray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def inv(T: FloatArray) -> FloatArray:
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ T[:3, 3]
    return out


def apply(T: FloatArray, points: ArrayLike) -> FloatArray:
    return np.asarray(points, dtype=np.float64) @ T[:3, :3].T + T[:3, 3]


def box_vertices(lo: Iterable[float], hi: Iterable[float]) -> FloatArray:
    return np.array(list(product(*zip(lo, hi, strict=False))), dtype=np.float64)


def look_at(eye: ArrayLike, target: ArrayLike, up: ArrayLike = (0, 1, 0)) -> FloatArray:
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    d = target - eye
    if np.linalg.norm(d) < 1e-9:
        raise ValueError("Look-at eye and target must differ")
    d /= np.linalg.norm(d)
    u = np.asarray(up, float)
    if np.linalg.norm(u) < 1e-9:
        raise ValueError("Reference up must be nonzero")
    u /= np.linalg.norm(u)
    if abs(d @ u) > 0.98:
        u = np.eye(3)[np.argmin(np.abs(d))]
    right = np.cross(d, u)
    right /= np.linalg.norm(right)
    T = np.eye(4)
    T[:3, :3] = np.column_stack((right, np.cross(d, right), d))
    T[:3, 3] = eye
    return T


def project(points_B: ArrayLike, T_BC: FloatArray, camera: Record) -> tuple[FloatArray, FloatArray]:
    pc = apply(inv(T_BC), points_B)
    z = pc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = pc[:, :2] / z[:, None]
    uv = uv * [camera["fx"], camera["fy"]] + [camera["cx"], camera["cy"]]
    return uv, z


def image_contains(uv: FloatArray, z: FloatArray, camera: Record, margin_px: ArrayLike) -> bool:
    m = np.broadcast_to(margin_px, (2,))
    return bool(
        np.all(z > 0)
        and np.isfinite(uv).all()
        and np.all(uv >= m)
        and np.all(uv <= np.array([camera["width"] - 1, camera["height"] - 1]) - m)
    )


def polygon_area(poly: ArrayLike) -> float:
    p = np.asarray(poly, float)
    if len(p) < 3:
        return 0.0
    return abs(float(p[:, 0] @ np.roll(p[:, 1], 1) - p[:, 1] @ np.roll(p[:, 0], 1))) * 0.5


def clip_polygon(poly: FloatArray, rect: Sequence[float]) -> FloatArray:
    """Sutherland-Hodgman clipping; rect is continuous [x0,y0,x1,y1]."""
    out = [np.asarray(p, float) for p in poly]
    for axis, bound, sign in [(0, rect[0], 1), (0, rect[2], -1), (1, rect[1], 1), (1, rect[3], -1)]:
        src, out = out, []
        if not src:
            break
        a = src[-1]
        for b in src:
            inside_a = sign * (a[axis] - bound) >= 0
            inside_b = sign * (b[axis] - bound) >= 0
            if inside_a != inside_b:
                t = (bound - a[axis]) / (b[axis] - a[axis])
                out.append(a + t * (b - a))
            if inside_b:
                out.append(b)
            a = b
    return np.asarray(out).reshape(-1, 2)


def tray_ratio(uv: FloatArray, camera: Record, rect: Sequence[float] | None = None) -> float:
    if rect is None:
        rect = [0, 0, camera["width"], camera["height"]]
    return polygon_area(clip_polygon(uv, rect)) / ((rect[2] - rect[0]) * (rect[3] - rect[1]))


def angle_deg(a: ArrayLike, b: ArrayLike) -> float:
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1, 1))))


def pose_error_between(first: FloatArray, second: FloatArray) -> tuple[float, float]:
    """Return translation distance in meters and rotation angle in degrees."""
    position = np.linalg.norm(first[:3, 3] - second[:3, 3])
    rotation = Rotation.from_matrix(first[:3, :3].T @ second[:3, :3]).magnitude()
    return float(position), float(np.degrees(rotation))
