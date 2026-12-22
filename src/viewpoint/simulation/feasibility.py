"""Expose shared geometry checks in the format used by simulation reports."""

from __future__ import annotations

from typing import TYPE_CHECKING

from viewpoint.planning.feasibility import (
    check_detailed as _shared_check,
)

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray, Record


def check_detailed(cfg: Record, T_BC: FloatArray, height_index: int) -> tuple[Record, str | None]:
    """Return geometry diagnostics using the simulation result schema."""
    metrics, reason = _shared_check(cfg, T_BC, height_index)
    metrics.pop("depth_margin_px", None)
    return metrics, reason


def check(cfg: Record, T_BC: FloatArray, height_index: int) -> tuple[Record | None, str | None]:
    """Return accepted metrics, or a rejection reason for this candidate."""
    metrics, reason = check_detailed(cfg, T_BC, height_index)
    if reason is not None:
        return None, reason
    metrics.pop("food_z", None)
    return metrics, None
