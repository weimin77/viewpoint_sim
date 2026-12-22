"""Shared geometry and simulation export helpers."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from numpy.typing import ArrayLike

    from viewpoint.core.types import Record


def crop_box(food_uv: ArrayLike, tray_uv: ArrayLike, camera: Record, padding: float) -> list[int]:
    p = np.vstack((food_uv, tray_uv))
    lo = np.maximum(np.floor(p.min(0) - padding), [0, 0]).astype(int)
    hi = np.minimum(np.ceil(p.max(0) + padding) + 1, [camera["width"], camera["height"]]).astype(int)
    return [int(lo[0]), int(lo[1]), int(hi[0]), int(hi[1])]


def cropped_intrinsics(camera: Record, rect: list[int]) -> Record:
    out = dict(camera)
    x0, y0, x1, y1 = rect
    out.update(width=x1 - x0, height=y1 - y0, cx=camera["cx"] - x0, cy=camera["cy"] - y0)
    return out


def projection_matrix(camera: Record, near: float = 0.01, far: float = 2.0) -> list[float]:
    """OpenGL projection for OpenCV pixels, including an off-center principal point.

    Pixel centers are integers in OpenCV; the half-pixel shift maps to raster centers.
    Returns a column-major list for PyBullet.
    """
    w, h = camera["width"], camera["height"]
    fx, fy, cx, cy = (camera[k] for k in ("fx", "fy", "cx", "cy"))
    P = np.array(
        [
            [2 * fx / w, 0, 1 - 2 * (cx + 0.5) / w, 0],
            [0, 2 * fy / h, 2 * (cy + 0.5) / h - 1, 0],
            [0, 0, -(far + near) / (far - near), -2 * far * near / (far - near)],
            [0, 0, -1, 0],
        ]
    )
    return list(P.flatten(order="F"))
