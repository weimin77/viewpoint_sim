"""Command-line entry points for the MuJoCo simulation."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import TYPE_CHECKING

from viewpoint.simulation.config import load_config

if TYPE_CHECKING:
    from collections.abc import Sequence


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="MuJoCo + myCobot Pro 630 constrained viewpoint simulation")
    sub = p.add_subparsers(dest="command", required=True)
    desktop = sub.add_parser("gui", help="Open the simulation desktop and camera preview")
    desktop.add_argument("--config")
    desktop.add_argument("--result", default="outputs/demo")
    desktop.add_argument("--speed", type=float, default=4.0)
    web = sub.add_parser("web", help="Serve the simulation in a browser")
    web.add_argument("--config")
    web.add_argument(
        "--host", default="127.0.0.1", help="Bind address; 0.0.0.0 listens on every interface (trusted LAN only)"
    )
    web.add_argument("--port", type=int, default=8765)
    web.add_argument("--speed", type=float, default=4.0)
    web.add_argument(
        "--robot-host", help="RoboFlow host, or comma-separated candidates tried in order; the last good one is reused"
    )
    web.add_argument("--pi-ssh", help="SSH alias of the Raspberry Pi; enables on-demand real D405 captures")
    web.add_argument(
        "--pi-grab-script",
        default="/home/pi/realsense_ws/src/pi_grab_color.py",
        help="Grab script on the Pi, run over SSH when the page requests a real frame",
    )
    web.add_argument(
        "--real-speed",
        type=int,
        default=400,
        help="set_angles speed used by the one-click serial acquisition (default 400)",
    )
    run_parser = sub.add_parser("run", help="Generate and capture new views")
    run_parser.add_argument("--config")
    run_parser.add_argument("--output", default="outputs/my_run")
    mode = run_parser.add_mutually_exclusive_group()
    mode.add_argument("--gui", action="store_true")
    mode.add_argument("--headless", action="store_true")
    run_parser.add_argument(
        "--speed",
        type=float,
        default=4.0,
        help="GUI playback speed multiplier; 1.0 = realtime. Never affects recorded data",
    )
    rep = sub.add_parser("replay", help="Replay saved joint paths")
    rep.add_argument("--result", default="outputs/demo")
    rep.add_argument("--headless", action="store_true")
    rep.add_argument(
        "--gif",
        metavar="PATH",
        help="Write a preview animation here and exit; opens no window and cannot be combined with --physics",
    )
    rep.add_argument("--physics", action="store_true", help="Execute with MuJoCo position servos")
    rep.add_argument(
        "--speed",
        type=float,
        default=4.0,
        help="GUI playback speed multiplier; 1.0 = realtime. Never affects recorded data",
    )
    rep.add_argument("--no-controls", action="store_true", help="Do not open the speed/reset control window")
    check = sub.add_parser("check", help="Validate model, calibration settings, and initial collision")
    check.add_argument("--config")
    frames = sub.add_parser("frames", help="Report the calibrated camera/flange/TCP frames without touching the robot")
    frames.add_argument("--config")
    frames.add_argument(
        "--joints",
        nargs=6,
        type=float,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="Joint angles in degrees; defaults to robot.home_q_rad",
    )
    frames.add_argument(
        "--controller-tcp",
        nargs=6,
        type=float,
        metavar=("X", "Y", "Z", "RX", "RY", "RZ"),
        help="Read-only controller TCP pose in mm/deg, for a diagnostic camera position",
    )
    frames.add_argument("--json", action="store_true", help="Print the report as JSON")
    export = sub.add_parser("export-model", help="Export standalone MJCF for the MuJoCo viewer")
    export.add_argument("--config")
    export.add_argument("--output", default="models/default_scene.xml")
    view = sub.add_parser("view", help="Open interactive MuJoCo model with actuator controls")
    view.add_argument("--config")
    a = p.parse_args(argv)
    try:
        if a.command == "gui":
            from viewpoint.interfaces import interface

            return interface("viewpoint-desktop")(config=a.config, result=a.result, speed=a.speed)
        if a.command == "web":
            from viewpoint.interfaces import interface

            return interface("viewpoint-web")(
                config=a.config,
                host=a.host,
                port=a.port,
                speed=a.speed,
                robot_host=a.robot_host,
                pi_ssh=a.pi_ssh,
                pi_grab_script=a.pi_grab_script,
                real_speed=a.real_speed,
            )
        if a.command == "replay":
            from viewpoint.simulation.replay import replay

            replay(a.result, not a.headless, a.gif, a.physics, a.speed, not a.no_controls)
            return 0
        if a.command == "frames":
            from viewpoint.calibration import format_frame_report, frame_report

            report = frame_report(a.config, joints_deg=a.joints, controller_tcp=a.controller_tcp)
            print(json.dumps(report, indent=2, ensure_ascii=False) if a.json else format_frame_report(report))
            return 0
        from viewpoint.simulation.world import World

        cfg = load_config(getattr(a, "config", None))
        with World(cfg, gui=getattr(a, "gui", False) or a.command == "view", speed=getattr(a, "speed", 4.0)) as world:
            if a.command == "check":
                reason = world.collision(world.q)
                print(
                    json.dumps(
                        dict(
                            engine="mujoco",
                            robot=cfg["robot"]["model"],
                            home_collision=reason,
                            joints=world.kin.names,
                            crop_mode=cfg["postprocess"]["crop_mode"],
                            z_jitter_m=cfg["sampling"]["z_jitter_m"],
                        ),
                        indent=2,
                    )
                )
                return 2 if reason else 0
            if a.command == "export-model":
                world.export_scene(a.output)
                print(Path(a.output).resolve())
                return 0
            if a.command == "view":
                import mujoco

                while world.viewer is not None and world.viewer.is_running():
                    tic = time.monotonic()
                    mujoco.mj_step(world.model, world.data)
                    world.viewer.sync()
                    time.sleep(max(0, world.model.opt.timestep - (time.monotonic() - tic)))
                return 0
            from viewpoint.simulation.planner import run

            summary = run(world, a.output)
            print(json.dumps(summary, indent=2, ensure_ascii=False))
            print("Open", Path(a.output).resolve() / "report.html")
            return 0 if summary["complete"] else 2
    except KeyboardInterrupt:
        return 130
    except (ValueError, FileExistsError, RuntimeError) as error:
        print("Error:", error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
