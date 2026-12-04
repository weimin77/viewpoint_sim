"""Record read-only controller poses for the joint/frame mapping study.

The recorder never sends a command. It samples the controller with one
persistent connection and writes one entry each time the robot holds a new
attitude long enough, so the operator can hand-drive it through several poses
and every settle point is captured once.

    python scripts/record_robot_poses.py --host 10.12.94.245 --max-poses 6

Output defaults to ``outputs/robot_poses/poses.jsonl`` (gitignored).
"""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from time import monotonic, sleep, time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from viewpoint_sim.telemetry import RobotDisabledError, RoboFlowTelemetry, retry_delay  # noqa: E402


def _pose_distance(last, sample, min_joint_move, min_tcp_move):
    """True when the sample is far enough from the last recorded pose."""
    if last is None:
        return True
    joints = np.abs(np.array(sample["joints_deg"]) - np.array(last["joints_deg"]))
    tcp = np.linalg.norm(np.array(sample["tcp_pose"][:3]) - np.array(last["tcp_pose_mm_deg"][:3]))
    return bool(joints.max() >= min_joint_move or tcp >= min_tcp_move)


def _status(index, sample):
    joints = " ".join(f"{value:8.2f}" for value in sample["joints_deg"])
    tcp = " ".join(f"{value:9.2f}" for value in sample["tcp_pose"][:3])
    return f"[{index:02d}] {joints} | TCP {tcp}"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245", help="RoboFlow host or comma-separated list")
    parser.add_argument("--out", default="outputs/robot_poses/poses.jsonl")
    parser.add_argument("--interval", type=float, default=0.5, help="sample period in seconds")
    parser.add_argument("--settle", type=float, default=1.5, help="seconds a pose must hold")
    parser.add_argument("--stable-joint-deg", type=float, default=0.15)
    parser.add_argument("--stable-tcp-mm", type=float, default=1.0)
    parser.add_argument("--min-joint-move", type=float, default=5.0, help="degrees")
    parser.add_argument("--min-tcp-move", type=float, default=20.0, help="millimetres")
    parser.add_argument("--max-poses", type=int, default=6)
    args = parser.parse_args(argv)
    if args.interval <= 0 or args.settle < 0 or args.max_poses < 1:
        parser.error("interval must be positive, settle nonnegative and max-poses >= 1")

    hosts = [host.strip() for host in args.host.split(",") if host.strip()]
    source = RoboFlowTelemetry(hosts)
    output = Path(args.out)
    output.parent.mkdir(parents=True, exist_ok=True)
    records = []
    if output.exists():
        for line in output.read_text(encoding="utf-8").splitlines():
            if line.strip():
                try:
                    records.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    if records:
        print(f"Continuing: {len(records)} pose(s) already in {output}.", flush=True)
    last_sample = None
    stable_since = None
    failures = 0
    disabled_reported = 0.0
    print(f"Recording read-only poses to {output} (Ctrl+C to stop).", flush=True)
    print("Hold the arm still for a moment at each attitude; no command is sent.", flush=True)
    try:
        with output.open("a", encoding="utf-8") as log:
            while len(records) < args.max_poses:
                try:
                    sample = source.read()
                    failures = 0
                    delay = args.interval
                except RobotDisabledError as error:
                    if monotonic() - disabled_reported > 10.0:
                        disabled_reported = monotonic()
                        print(f"  robot is not enabled ({error}); re-enable it and hold the pose", flush=True)
                    stable_since = None
                    monotonic_wait(min(2.0, args.interval * 4))
                    continue
                except (OSError, RuntimeError, ValueError, json.JSONDecodeError) as error:
                    failures += 1
                    delay = retry_delay(args.interval, failures, cap=10.0)
                    print(f"  feedback unavailable ({failures}): {error}; retry in {delay:.1f}s", flush=True)
                    stable_since = None
                    monotonic_wait(delay)
                    continue
                now = monotonic()
                if not sample["enabled"]:
                    stable_since = None
                    monotonic_wait(delay)
                    continue
                if last_sample is not None:
                    joint_delta = np.abs(np.array(sample["joints_deg"])
                                         - np.array(last_sample["joints_deg"])).max()
                    tcp_delta = np.linalg.norm(np.array(sample["tcp_pose"][:3])
                                               - np.array(last_sample["tcp_pose"][:3]))
                    moving = sample["moving"] or joint_delta > args.stable_joint_deg or tcp_delta > args.stable_tcp_mm
                else:
                    moving = sample["moving"]
                last_sample = sample
                if moving:
                    stable_since = None
                    monotonic_wait(delay)
                    continue
                if stable_since is None:
                    stable_since = now
                if now - stable_since < args.settle:
                    monotonic_wait(delay)
                    continue
                if not _pose_distance(records[-1] if records else None, sample,
                                      args.min_joint_move, args.min_tcp_move):
                    monotonic_wait(delay)
                    continue
                record = {
                    "index": len(records) + 1,
                    "captured_utc": datetime.now(timezone.utc).isoformat(),
                    "unix_s": time(),
                    "joints_deg": [float(value) for value in sample["joints_deg"]],
                    "tcp_pose_mm_deg": [float(value) for value in sample["tcp_pose"]],
                    "moving": bool(sample["moving"]),
                }
                records.append(record)
                log.write(json.dumps(record, ensure_ascii=False) + "\n")
                log.flush()
                print(f"Pose {record['index']} recorded: {_status(record['index'], sample)}", flush=True)
                if record["index"] < args.max_poses:
                    print(f"Move to attitude {record['index'] + 1} and hold it still.", flush=True)
                stable_since = None
                monotonic_wait(delay)
    except KeyboardInterrupt:
        print("Interrupted.", flush=True)
    finally:
        source.close()
    print(f"Finished with {len(records)} pose(s) in {output}.", flush=True)
    return 0 if records else 1


def monotonic_wait(seconds):
    sleep(max(0.0, seconds))


if __name__ == "__main__":
    raise SystemExit(main())
