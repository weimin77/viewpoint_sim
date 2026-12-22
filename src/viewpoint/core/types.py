"""Shared array and configuration types. Keep optional device SDKs out of imports."""

from typing import Any, TypeAlias, TypedDict

import numpy as np
from numpy.typing import NDArray

FloatArray: TypeAlias = NDArray[np.float64]
ImageArray: TypeAlias = NDArray[np.uint8]
DepthArray: TypeAlias = NDArray[np.uint16]
# Open-ended JSON objects at configuration and recording boundaries.
Record: TypeAlias = dict[str, Any]


class SamplingConfig(TypedDict):
    heights_above_tray_m: list[float]
    max_attempts_per_height: int
    min_axis_angle_deg: float
    target_per_height: int
    deduplicate_across_heights: bool
    z_jitter_m: float
