"""Lazily loaded package version provider."""

from __future__ import annotations

from importlib.metadata import PackageNotFoundError, version

try:
    __version__ = version("mujoco-food-viewpoint-sim")
except PackageNotFoundError:  # running directly from a source checkout
    __version__ = "0.0.0+unknown"
