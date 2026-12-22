"""Guarded single-joint step for the supervised L1 check.

Reads the controller, verifies enabled/idle, clears the queue, sends one
``set_angles`` command and waits for the strict station ack. Without
``--execute`` it only prints the plan.

    python -m viewpoint.robot.joint_step --joint 1 --delta 2 --speed 200 --execute
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.robot.robot_link import Link, RobotLinkError, command_station, read_state
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import load_config
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from collections.abc import Sequence

ROOT = Path.cwd()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--joint", type=int, required=True, choices=range(1, 7))
    parser.add_argument("--delta", type=float, required=True, help="degrees, relative to the current pose")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--margin-deg", type=float, default=8.0)
    parser.add_argument("--execute", action="store_true", help="actually send set_angles")
    args = parser.parse_args(argv)

    cfg = load_config()
    kin = Kinematics(
        PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"]
    )
    lower, upper = np.degrees(kin.lower), np.degrees(kin.upper)
    link = Link(args.host)
    link.connect()
    try:
        state = read_state(link)
        print(
            f"before: enabled={state['enabled']} moving={state['moving']} "
            f"angles={np.round(state['angles'], 3).tolist()}"
        )
        target = state["angles"].copy()
        target[args.joint - 1] += args.delta
        margin = np.minimum(target - lower, upper - target)
        print(f"target: {np.round(target, 3).tolist()}  min joint margin {margin.min():.1f} deg")
        if margin.min() < args.margin_deg:
            print("ABORT: target leaves less than the required joint margin")
            return 2
        if not args.execute:
            print("dry-run: no command sent (add --execute)")
            return 0
        ack = command_station(link, target, speed=args.speed, lower=lower, upper=upper, margin_deg=args.margin_deg)
        print(f"STATION COMPLETE: error {ack['error_deg']:.3f} deg after {ack['samples']} samples")
        print(f"angles {np.round(ack['achieved_deg'], 3).tolist()}")
        print(f"tcp {np.round(ack['tcp_mm_deg'], 2).tolist()}")
        return 0
    except RobotLinkError as error:
        print(f"ABORT: {error}")
        try:
            reply = link.send("task_stop()\n")
            print(f"task_stop reply: {reply!r}")
        except Exception as stop_error:
            print(f"Unable to confirm task_stop: {stop_error}")
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
