"""Convert a planned rigid transform to a motion controller's Cartesian pose."""

from __future__ import annotations

from typing import TYPE_CHECKING, Literal, cast

from scipy.spatial.transform import Rotation

from .config import rigid_transform

if TYPE_CHECKING:
    from numpy.typing import ArrayLike


EulerAxes = Literal["xyz", "xzy", "yzx", "yxz", "zxy", "zyx", "XYZ", "XZY", "YZX", "YXZ", "ZXY", "ZYX"]


def matrix_to_euler_pose(transform: ArrayLike, *, axes: str, length_unit: str, angle_unit: str) -> list[float]:
    """Return [x, y, z, rx, ry, rz] from a transform with translation in meters.

    Lowercase axes denote rotations about fixed axes and uppercase axes about
    moving axes. The output angles are arranged by axis name, X, Y, Z.
    """
    if len(axes) != 3 or set(axes.lower()) != set("xyz") or not (axes.islower() or axes.isupper()):
        raise ValueError("axes must be a permutation of xyz or XYZ")
    if length_unit not in ("m", "mm"):
        raise ValueError("length_unit must be m or mm")
    if angle_unit not in ("rad", "deg"):
        raise ValueError("angle_unit must be rad or deg")

    matrix = rigid_transform(transform, "transform")
    scale = 1000.0 if length_unit == "mm" else 1.0
    position: list[float] = (matrix[:3, 3] * scale).tolist()
    angles = Rotation.from_matrix(matrix[:3, :3]).as_euler(cast(EulerAxes, axes), degrees=angle_unit == "deg")
    by_axis = dict(zip(axes.lower(), angles.tolist(), strict=False))
    return position + [by_axis[axis] for axis in "xyz"]
