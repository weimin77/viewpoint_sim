"""Load the application services declared by the installed distribution."""

from functools import cache
from importlib.metadata import distribution
from types import ModuleType


@cache
def service(name: str) -> ModuleType:
    entries = distribution("mujoco-food-viewpoint-sim").entry_points
    entry = entries.select(group="viewpoint.services", name=name)[name]
    module = entry.load()
    if not isinstance(module, ModuleType):
        raise TypeError(f"Expected a service module for {name}")
    return module
