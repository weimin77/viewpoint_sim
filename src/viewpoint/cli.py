"""Run one Viewpoint command without importing unrelated backends."""

from __future__ import annotations

import argparse
import sys
from importlib import import_module
from typing import TYPE_CHECKING

from . import __version__

if TYPE_CHECKING:
    from collections.abc import Sequence

_COMMANDS = {
    "plan": ("planning.cli", "Generate candidate views offline using ideal arrivals"),
    "calibrate": ("calibration.solve_handeye", "Solve hand-eye calibration from recorded poses"),
    "segment": ("perception.food_mask", "Segment a recorded D405 capture"),
    "robot": ("robot.__main__", "Preview Pro 630 points or explicitly execute them"),
    "workstation": ("robot.desktop", "Open the Pro 630 workstation"),
    "capture": ("acquisition.real_capture_run", "Preview or explicitly execute a real capture run"),
    "simulate": ("simulation.cli", "Run simulated acquisition (alias for run)"),
    "run": ("simulation.cli", "Run simulated acquisition"),
    "gui": ("simulation.cli", "Open the simulation desktop"),
    "web": ("simulation.cli", "Serve the simulation in a browser"),
    "check": ("simulation.cli", "Check the MuJoCo workcell"),
    "frames": ("simulation.cli", "Inspect calibration frames"),
    "replay": ("simulation.cli", "Replay recorded trajectories"),
    "export-model": ("simulation.cli", "Export MJCF"),
    "view": ("simulation.cli", "Open the MuJoCo viewer"),
}


def main(argv: Sequence[str] | None = None) -> int | None:
    args = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(prog="viewpoint", description=__doc__)
    parser.add_argument("--version", action="version", version=__version__)
    commands = parser.add_subparsers(dest="command", required=True, metavar="COMMAND")
    for name, (_, help_text) in _COMMANDS.items():
        commands.add_parser(name, help=help_text, description=help_text)
    if not args or args[0] not in _COMMANDS or args[0] == "workstation":
        parser.parse_args(args)
    command, *rest = args
    module = _COMMANDS[command][0]
    if module == "simulation.cli":
        rest.insert(0, "run" if command == "simulate" else command)
    try:
        run = import_module(f"viewpoint.{module}").main
        status: int | None = run() if command == "workstation" else run(rest)
        return status
    except ModuleNotFoundError as exc:
        extra = {"mujoco": "sim", "PIL": "sim", "cv2": "vision", "pymycobot": "robot", "pyrealsense2": "camera"}.get(
            exc.name or ""
        )
        if extra is None:
            raise
        parser.error(f"Missing {exc.name}. Install the [{extra}] extra.")
