"""Resolve installed frontend commands only when explicitly requested."""

from collections.abc import Callable
from importlib.metadata import distribution
from typing import cast


def interface(name: str) -> Callable[..., int]:
    entries = distribution("mujoco-food-viewpoint-sim").entry_points
    command = entries.select(group="console_scripts", name=name)[name].load()
    if not callable(command):
        raise TypeError(f"Invalid interface command {name}")
    return cast(Callable[..., int], command)
