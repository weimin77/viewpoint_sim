"""Optical-axis separation by height layer or across the session."""

from __future__ import annotations

from typing import TYPE_CHECKING

from viewpoint.core.geometry import angle_deg

if TYPE_CHECKING:
    from collections.abc import Sequence

    from viewpoint.core.types import FloatArray, Record


def comparison_axes(
    cfg: Record, height_axes: Sequence[FloatArray], all_axes: Sequence[FloatArray]
) -> Sequence[FloatArray]:
    """Which already-accepted axes a new candidate must keep away from.

    ``height_axes`` holds the axes accepted on the current height layer,
    ``all_axes`` every axis accepted so far. ``deduplicate_across_heights``
    chooses between the two; it is off by default, so each height layer is free
    to reuse a direction that an earlier layer already covered.
    """
    return all_axes if cfg["sampling"]["deduplicate_across_heights"] else height_axes


def is_duplicate(cfg: Record, axis: FloatArray, known_axes: Sequence[FloatArray]) -> bool:
    """True if ``axis`` is closer than the configured minimum to any known axis."""
    threshold = cfg["sampling"]["min_axis_angle_deg"]
    return any(angle_deg(axis, known) < threshold for known in known_axes)


def min_pairwise_angle_deg(axes: Sequence[FloatArray]) -> float | None:
    """Return the smallest pairwise angle, or None for fewer than two axes."""
    return min((angle_deg(a, b) for i, a in enumerate(axes) for b in axes[i + 1 :]), default=None)


def duplicate_reason(
    cfg: Record, axis: FloatArray, height_axes: Sequence[FloatArray], all_axes: Sequence[FloatArray]
) -> str | None:
    """``"duplicate_axis"`` when the axis collides with an accepted one, else ``None``.

    Convenience so call sites read as a single gate instead of two lines.
    """
    known = comparison_axes(cfg, height_axes, all_axes)
    return "duplicate_axis" if is_duplicate(cfg, axis, known) else None
