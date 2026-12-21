"""Select a headless backend before importing MuJoCo on Linux servers."""

import os
import sys

if sys.platform.startswith("linux") and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
    os.environ.setdefault("MUJOCO_GL", "egl")
