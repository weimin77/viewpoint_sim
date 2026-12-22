"""Run the supervised hand-eye station series with one guarded connection.

Each station applies small joint steps around a base pose, waits for the arm to
settle, grabs a D405 frame on the Pi and records the URDF flange pose. Every
step repeats the L1 guards (enabled, idle, joint margin, settle check) and any
anomaly triggers ``task_stop``.

    python -m viewpoint.calibration.auto_handeye_series --execute

Without ``--execute`` it only prints the station plan.
"""

from __future__ import annotations

import argparse
import json
from datetime import UTC, datetime
from pathlib import Path
from time import monotonic, sleep
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.acquisition.real_capture import RemoteCapture
from viewpoint.robot.robot_link import Link
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import load_config
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from argparse import Namespace
    from collections.abc import Sequence

    from viewpoint.core.types import FloatArray, Record

ROOT = Path.cwd()

SIGNS = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
OFFSETS_DEG = np.array([0.0, 90.0, 0.0, 90.0, 0.0, 0.0])
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"
REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"
STATIONS = [
    (1, None, 0.0),
    (2, 0, 2.0),
    (3, 0, -2.0),
    (4, 1, 2.0),
    (5, 1, -2.0),
    (6, 2, 2.0),
    (7, 2, -2.0),
    (8, 3, 2.0),
    (9, 3, -2.0),
    (10, 4, 2.0),
    (11, 4, -2.0),
    (12, 5, 4.0),
]


def read_state(link: Link) -> Record:
    return {
        "enabled": link.exchange("state_check"),
        "moving": link.exchange("check_running"),
        "angles": np.array(link.exchange("get_angles"), dtype=np.float64),
    }


def move_to(
    link: Link, target: FloatArray, lower_deg: FloatArray, upper_deg: FloatArray, args: Namespace
) -> tuple[FloatArray, float, str]:
    state = read_state(link)
    if state["enabled"] != 1 or state["moving"] != 0:
        raise RuntimeError("robot must be enabled and idle")
    margin = np.minimum(target - lower_deg, upper_deg - target)
    if margin.min() < args.margin_deg:
        raise RuntimeError(f"target leaves only {margin.min():.1f} deg of joint margin")
    link.send("task_stop()\n")
    sleep(0.4)
    _current = np.array(link.exchange("get_angles"), dtype=np.float64)
    command = "set_angles(" + ",".join(f"{value:.3f}" for value in target) + f",{args.speed})\n"
    reply = link.send(command)
    deadline = monotonic() + args.timeout
    stable_since = None
    while monotonic() < deadline:
        sleep(0.15)
        angles = np.array(link.exchange("get_angles"), dtype=np.float64)
        moving = link.exchange("check_running")
        error = float(np.max(np.abs(angles - target)))
        if not moving and error <= args.settle_deg:
            stable_since = stable_since or monotonic()
            if monotonic() - stable_since >= args.settle_hold:
                return angles, error, reply
        else:
            stable_since = None
    raise RuntimeError("settle timeout")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--ssh", default="pi405")
    parser.add_argument("--out", default="outputs/handeye_fk")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--settle-deg", type=float, default=0.1)
    parser.add_argument("--settle-hold", type=float, default=0.4)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--margin-deg", type=float, default=8.0)
    parser.add_argument("--drift-deg", type=float, default=0.2)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)
    if args.speed < 100:
        parser.error("speed below 100 crawls; use >= 100")

    cfg = load_config()
    kin = Kinematics(
        PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"]
    )
    lower_deg, upper_deg = np.degrees(kin.lower), np.degrees(kin.upper)
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    link = Link(args.host)
    link.connect()
    records = []
    try:
        base_state = read_state(link)
        base = base_state["angles"].copy()
        print(f"base angles: {np.round(base, 3).tolist()}")
        if not args.execute:
            for index, joint, delta in STATIONS:
                target = base.copy()
                if joint is not None:
                    target[joint] += delta
                label = "base" if joint is None else f"J{joint + 1}{delta:+.1f}"
                print(f"  station {index:02d}: {label:>8s} -> {np.round(target, 2).tolist()}")
            print("dry-run: no command sent (add --execute)")
            return 0
        for index, joint, delta in STATIONS:
            target = base.copy()
            if joint is not None:
                target[joint] += delta
            label = "base" if joint is None else f"J{joint + 1}{delta:+.1f}"
            if joint is None:
                reply = ""
            else:
                _angles, error, reply = move_to(link, target, lower_deg, upper_deg, args)
            before = np.array(link.exchange("get_angles"), dtype=np.float64)
            tag = f"pose_{index:02d}"
            RemoteCapture(args.ssh, REMOTE_SCRIPT, REMOTE_DIR, out).grab(tag)
            after = np.array(link.exchange("get_angles"), dtype=np.float64)
            drift = float(np.max(np.abs(after - before)))
            if drift > args.drift_deg:
                raise RuntimeError(f"station {index}: arm moved {drift:.2f} deg during the grab")
            tcp = link.exchange("get_coords")
            if not isinstance(tcp, list):
                raise ValueError("Invalid TCP feedback")
            q_model = np.radians(SIGNS * before + OFFSETS_DEG)
            T_BF = kin.fk(q_model)
            record = {
                "index": index,
                "label": label,
                "captured_utc": datetime.now(UTC).isoformat(),
                "joints_deg": before.tolist(),
                "joints_model_deg": (SIGNS * before + OFFSETS_DEG).tolist(),
                "tcp_pose_mm_deg": [float(value) for value in tcp],
                "T_BF_m": T_BF.tolist(),
                "image": str((out / f"{tag}.png").relative_to(ROOT)).replace("\\", "/"),
                "drift_deg": drift,
                "set_angles_reply": reply,
            }
            records.append(record)
            print(
                f"station {index:02d} {label:>8s}: joints {np.round(before, 2).tolist()} drift {drift:.3f} deg",
                flush=True,
            )
        # Return to the base pose so the arm does not stay at an extreme.
        move_to(link, base, lower_deg, upper_deg, args)
        print("returned to base pose")
    except Exception as error:
        print(f"ABORT: {error}")
        try:
            reply = link.send("task_stop()\n")
            print(f"task_stop reply: {reply!r}")
        except Exception as stop_error:
            print(f"Unable to confirm task_stop: {stop_error}")
        return 1
    finally:
        log = out / "poses.jsonl"
        if records:
            log.write_text("\n".join(json.dumps(item, ensure_ascii=False) for item in records) + "\n", encoding="utf-8")
            print(f"wrote {len(records)} stations to {log}")
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
