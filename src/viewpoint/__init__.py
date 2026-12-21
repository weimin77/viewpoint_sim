"""Planning and acquisition tools for the myCobot Pro 630 workcell."""

from importlib import import_module
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from .calibration import compose_camera_mount
    from .planning import ViewpointPlanner, get_motion_points

__version__ = "0.3.0"
__all__ = ["ViewpointPlanner", "__version__", "compose_camera_mount", "get_motion_points"]
_LAZY = {
    "ViewpointPlanner": ".planning",
    "get_motion_points": ".planning",
    "compose_camera_mount": ".calibration",
}


def __getattr__(name: str) -> Any:
    if name not in _LAZY:
        raise AttributeError(name)
    value = getattr(import_module(_LAZY[name], __name__), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted({*globals(), *__all__})
