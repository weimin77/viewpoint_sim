"""Viewpoint planning and RGB-D acquisition."""

from __future__ import annotations

from importlib import import_module
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from ._private.version import __version__ as __version__
    from .calibration.frames import compose_camera_mount as compose_camera_mount
    from .planning.planner import ViewpointPlanner as ViewpointPlanner
    from .planning.planner import get_motion_points as get_motion_points

__all__ = ["ViewpointPlanner", "__version__", "compose_camera_mount", "get_motion_points"]

_LAZY: dict[str, tuple[str, str]] = {
    "__version__": ("._private.version", "__version__"),
    "ViewpointPlanner": (".planning.planner", "ViewpointPlanner"),
    "get_motion_points": (".planning.planner", "get_motion_points"),
    "compose_camera_mount": (".calibration.frames", "compose_camera_mount"),
}


def __getattr__(name: str) -> Any:
    """Resolve public attributes lazily and cache the loaded object."""
    try:
        module_name, attr = _LAZY[name]
    except KeyError:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}") from None
    value = getattr(import_module(module_name, __name__), attr)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted({*globals(), *__all__})
