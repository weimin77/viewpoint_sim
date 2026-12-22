"""Viewer lifecycle shared by native, desktop and browser renderers."""

from typing import Protocol

from mujoco import MjvCamera, MjvOption


class Viewer(Protocol):
    cam: MjvCamera
    opt: MjvOption

    def close(self) -> None: ...
    def is_running(self) -> bool: ...
    def sync(self) -> None: ...
