"""Preview or execute the configured myCobot Pro 630 viewpoint sequence."""

from __future__ import annotations

import argparse
import json
import logging
import sys
from dataclasses import asdict
from typing import TYPE_CHECKING

from viewpoint.perception.camera import realsense_capture
from viewpoint.planning import get_motion_points, matrix_to_euler_pose
from viewpoint.robot.controller import Settings, execute_points, select_points

if TYPE_CHECKING:
    from collections.abc import Sequence

    from viewpoint.robot.controller import MotionArrival


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", help="Path to the site's robot configuration")
    parser.add_argument("--execute", action="store_true", help="Connect and move the physical robot")
    parser.add_argument("--camera-serial", help="RealSense device serial number")
    parser.add_argument("--capture-output", help="New directory for RGB-D captures")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--point", action="append", help="Candidate ID. Repeat in execution order.")
    selection.add_argument("--all", action="store_true", help="Select all planned points")
    args = parser.parse_args(argv)
    if args.execute and not args.robot_config:
        parser.error("--execute requires --robot-config")
    if args.execute and not (args.point or args.all):
        parser.error("--execute requires --point or --all")
    if bool(args.camera_serial) != bool(args.capture_output):
        parser.error("--camera-serial and --capture-output must be provided together")
    if args.camera_serial and not args.execute:
        parser.error("RealSense capture requires --execute")

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        points = select_points(get_motion_points(), args.point)
        settings = Settings.load(args.robot_config) if args.robot_config else None
        if not args.execute:
            frame = "controller_base_tcp_mm_deg" if settings else "planner_B_flange"
            for point in points:
                pose = (
                    point.pose
                    if settings is None
                    else matrix_to_euler_pose(
                        settings.tcp_target(point), axes=settings.axes, length_unit="mm", angle_unit="deg"
                    )
                )
                print(json.dumps(dict(id=point.id, height_index=point.height_index, pose=pose, pose_frame=frame)))
            return 0

        if settings is None:
            raise ValueError("Robot settings required for execution")

        def report_arrival(arrival: MotionArrival) -> None:
            print(json.dumps(asdict(arrival), allow_nan=False), flush=True)

        if args.camera_serial:
            with realsense_capture(args.camera_serial, args.capture_output) as capture:

                def capture_and_report(arrival: MotionArrival) -> None:
                    report_arrival(arrival)
                    capture(arrival)

                execute_points(settings, points, on_capture=capture_and_report)
        else:
            execute_points(settings, points, on_capture=report_arrival)
        return 0
    except (Exception, KeyboardInterrupt) as error:
        print(f"Stopped - {str(error) or type(error).__name__}", file=sys.stderr)
        for note in getattr(error, "__notes__", ()):
            print(note, file=sys.stderr)
        return 130 if isinstance(error, KeyboardInterrupt) else 1


if __name__ == "__main__":
    raise SystemExit(main())
