"""Geometric screening for rectified RGB and depth camera models."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from viewpoint.core.geometry import angle_deg, box_vertices, image_contains, project, tray_ratio

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray, Record


def padded_food_corners(cfg: Record) -> FloatArray:
    """The 8 corners of the Food ROI grown by ``roi.margin_m``.

    The margin is not cosmetic: it is the border budget that keeps a pose which
    "just fits" from being accepted and then clipped after a small calibration
    error.
    """
    roi = cfg["roi"]
    pad = roi["margin_m"]
    return box_vertices(np.asarray(roi["food_min_B"], float) - pad, np.asarray(roi["food_max_B"], float) + pad)


def image_margin_px(cfg: Record, camera: Record | None = None) -> FloatArray:
    """Safe-margin in pixels, as (horizontal, vertical)."""
    if camera is None:
        camera = cfg["camera"]["rgb"]
    fraction = np.asarray(cfg["sampling"]["image_margin_fraction"], float)
    return np.asarray(fraction * [camera["width"], camera["height"]], dtype=np.float64)


def tray_threshold(cfg: Record, height_index: int) -> float:
    """Configured minimum tray ratio for this height layer.

    Raises if the threshold list and the height list disagree, because a silent
    default here would quietly disable the gate.
    """
    sampling = cfg["sampling"]
    thresholds = sampling["tray_min_ratio_by_height"]
    if len(thresholds) != len(sampling["heights_above_tray_m"]):
        raise ValueError("tray_min_ratio_by_height must have one entry per configured height")
    return float(thresholds[height_index])


def check_detailed(cfg: Record, T_BC: FloatArray, height_index: int) -> tuple[Record, str | None]:
    """Run the gates, keeping partial metrics on failure.

    Returns ``(metrics, reason)``. ``reason`` is ``None`` when the pose passes,
    otherwise one of the strings below; ``metrics`` is always a dict, holding
    only the quantities computed before the failing gate.
    """
    roi, cam, sampling = cfg["roi"], cfg["camera"], cfg["sampling"]
    T_BC = np.asarray(T_BC, float)

    food = padded_food_corners(cfg)
    margin = image_margin_px(cfg, cam["rgb"])

    # -- Gate 1: the whole 3D box lands inside the RGB frame -------------------
    uv, z = project(food, T_BC, cam["rgb"])
    if not image_contains(uv, z, cam["rgb"], margin):
        return {"food_uv": uv.tolist(), "food_z": z.tolist()}, "food_out_of_rgb_fov"

    # -- Gate 2: same test against the depth camera ---------------------------
    duv, dz = project(food, T_BC @ np.asarray(cam["T_CD"], float), cam["depth"])
    depth_margin = image_margin_px(cfg, cam["depth"])
    if not image_contains(duv, dz, cam["depth"], depth_margin):
        return ({"food_uv": uv.tolist(), "food_z": z.tolist(), "food_depth_uv": duv.tolist()}, "food_out_of_depth_fov")

    # -- Gate 3: is the whole box inside the sensor's working range? ----------
    lo, hi = cam["depth_range_m"]
    if np.min(dz) < lo or np.max(dz) > hi:
        return (
            {
                "food_uv": uv.tolist(),
                "food_z": z.tolist(),
                "roi_depth_min_m": float(np.min(dz)),
                "roi_depth_max_m": float(np.max(dz)),
            },
            "depth_range",
        )

    # -- Gate 4: tilt of the optical axis away from straight down -------------
    tilt = angle_deg(T_BC[:3, 2], [0, 0, -1])
    if tilt > sampling["max_tilt_deg"]:
        return ({"food_uv": uv.tolist(), "food_z": z.tolist(), "tilt_deg": tilt}, "tilt")

    # -- Gate 5: the tray must be in front of the camera ----------------------
    tuv, tz = project(np.asarray(roi["tray_corners_B"], float), T_BC, cam["rgb"])
    if np.any(tz <= 0):
        return ({"food_uv": uv.tolist(), "food_z": z.tolist(), "tilt_deg": tilt}, "tray_behind_camera")

    # -- Gate 6: how much of the frame does the tray cover? -------------------
    ratio = tray_ratio(tuv, cam["rgb"])
    metrics = {
        "food_uv": uv.tolist(),
        "food_z": z.tolist(),
        "tray_uv": tuv.tolist(),
        "tray_ratio_raw": ratio,
        "roi_depth_min_m": float(np.min(dz)),
        "roi_depth_max_m": float(np.max(dz)),
        "tilt_deg": tilt,
        "margin_px": margin.tolist(),
        "depth_margin_px": depth_margin.tolist(),
    }
    if ratio < tray_threshold(cfg, height_index):
        return metrics, "tray_ratio"
    return metrics, None
