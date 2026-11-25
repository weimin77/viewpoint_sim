"""Expose shared geometry checks in the format used by simulation reports."""

from real_viewpoint_planning.viewpoint_planning.feasibility import (
    check_detailed as _shared_check,
    image_margin_px,
    padded_food_corners,
    tray_threshold,
)


def check_detailed(cfg, T_BC, height_index):
    """Return geometry diagnostics using the simulation result schema."""
    metrics, reason = _shared_check(cfg, T_BC, height_index)
    metrics.pop("depth_margin_px", None)
    return metrics, reason


def check(cfg, T_BC, height_index):
    """Return accepted metrics, or a rejection reason for this candidate."""
    metrics, reason = check_detailed(cfg, T_BC, height_index)
    if reason is not None:
        return None, reason
    metrics.pop("food_z", None)
    return metrics, None
