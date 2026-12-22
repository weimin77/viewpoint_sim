"""Generate camera poses and screen measured poses for a calibrated workcell."""

from importlib import import_module
from typing import TYPE_CHECKING, Any

from .planner import (
    Arrival,
    Candidate,
    MotionPoint,
    PoseCheck,
    ViewpointPlanner,
    get_motion_points,
    motion_points_from_config,
)

if TYPE_CHECKING:
    from .config import load_config
    from .motion_interface import matrix_to_euler_pose

__all__ = [
    "Arrival",
    "Candidate",
    "MotionPoint",
    "PoseCheck",
    "ViewpointPlanner",
    "get_motion_points",
    "load_config",
    "matrix_to_euler_pose",
    "motion_points_from_config",
]


def __getattr__(name: str) -> Any:
    providers = {"load_config": ".config", "matrix_to_euler_pose": ".motion_interface"}
    if name not in providers:
        raise AttributeError(name)
    value = getattr(import_module(providers[name], __name__), name)
    globals()[name] = value
    return value
