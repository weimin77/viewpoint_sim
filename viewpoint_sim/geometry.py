"""Shared geometry and simulation export helpers."""
import numpy as np

from real_viewpoint_planning.viewpoint_planning.geometry import (
    angle_deg,
    apply,
    box_vertices,
    clip_polygon,
    image_contains,
    inv,
    look_at,
    polygon_area,
    pose_error_between,
    project,
    transform,
    tray_ratio,
)


def crop_box(food_uv, tray_uv, camera, padding):
    p = np.vstack((food_uv, tray_uv))
    lo = np.maximum(np.floor(p.min(0) - padding), [0, 0]).astype(int)
    hi = np.minimum(np.ceil(p.max(0) + padding) + 1,
                    [camera["width"], camera["height"]]).astype(int)
    return [int(lo[0]), int(lo[1]), int(hi[0]), int(hi[1])]


def cropped_intrinsics(camera, rect):
    out = dict(camera)
    x0, y0, x1, y1 = rect
    out.update(width=x1-x0, height=y1-y0, cx=camera["cx"]-x0, cy=camera["cy"]-y0)
    return out


def projection_matrix(camera, near=.01, far=2.):
    """OpenGL projection for OpenCV pixels, including an off-center principal point.

    Pixel centers are integers in OpenCV; the half-pixel shift maps to raster centers.
    Returns a column-major list for PyBullet.
    """
    w, h = camera["width"], camera["height"]
    fx, fy, cx, cy = (camera[k] for k in ("fx", "fy", "cx", "cy"))
    P = np.array([[2*fx/w, 0, 1-2*(cx+.5)/w, 0],
                  [0, 2*fy/h, 2*(cy+.5)/h-1, 0],
                  [0, 0, -(far+near)/(far-near), -2*far*near/(far-near)],
                  [0, 0, -1, 0]])
    return P.flatten(order="F").tolist()
