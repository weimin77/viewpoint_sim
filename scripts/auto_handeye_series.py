"""Run the supervised hand-eye station series with one guarded connection.

Each station applies small joint steps around a base pose, waits for the arm to
settle, grabs a D405 frame on the Pi and records the URDF flange pose. Every
step repeats the L1 guards (enabled, idle, joint margin, settle check) and any
anomaly triggers ``task_stop``.

    python scripts/auto_handeye_series.py --execute

Without ``--execute`` it only prints the station plan.
"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
from time import monotonic, sleep

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from joint_step import Link  # noqa: E402
from viewpoint_sim.config import ROOT as PACKAGE_ROOT, load_config  # noqa: E402
from viewpoint_sim.kinematics import Kinematics  # noqa: E402

SIGNS = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
OFFSETS_DEG = np.array([0.0, 90.0, 0.0, 90.0, 0.0, 0.0])
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"
REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"
STATIONS = [
    (1, None, 0.0),
    (2, 0, 2.0), (3, 0, -2.0),
    (4, 1, 2.0), (5, 1, -2.0),
    (6, 2, 2.0), (7, 2, -2.0),
    (8, 3, 2.0), (9, 3, -2.0),
    (10, 4, 2.0), (11, 4, -2.0),
    (12, 5, 4.0),
]


def read_state(link):
    return {
        "enabled": link.exchange("state_check"),
        "moving": link.exchange("check_running"),
        "angles": np.array(link.exchange("get_angles"), dtype=float),
    }


def move_to(link, target, lower_deg, upper_deg, args):
    state = read_state(link)
    if state["enabled"] != 1 or state["moving"] != 0:
        raise RuntimeError("robot must be enabled and idle")
    margin = np.minimum(target - lower_deg, upper_deg - target)
    if margin.min() < args.margin_deg:
        raise RuntimeError(f"target leaves only {margin.min():.1f} deg of joint margin")
    link.send("task_stop()\n")
    sleep(0.4)
    current = np.array(link.exchange("get_angles"), dtype=float)
    command = "set_angles(" + ",".join(f"{value:.3f}" for value in target) + f",{args.speed})\n"
    reply = link.send(command)
    deadline = monotonic() + args.timeout
    stable_since = None
    while monotonic() < deadline:
        sleep(0.15)
        angles = np.array(link.exchange("get_angles"), dtype=float)
        moving = link.exchange("check_running")
        error = float(np.max(np.abs(angles - target)))
        if not moving and error <= args.settle_deg:
            stable_since = stable_since or monotonic()
            if monotonic() - stable_since >= args.settle_hold:
                return angles, error, reply
        else:
            stable_since = None
    raise RuntimeError("settle timeout")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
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
    kin = Kinematics(PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                     cfg["robot"]["base_position_B_m"])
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
                angles = base.copy()
                reply = ""
            else:
                angles, error, reply = move_to(link, target, lower_deg, upper_deg, args)
            before = np.array(link.exchange("get_angles"), dtype=float)
            tag = f"pose_{index:02d}"
            subprocess.run(["ssh", args.ssh,
                            f"python3 {REMOTE_SCRIPT} --tag {tag} --out {REMOTE_DIR}"],
                           check=True, capture_output=True, text=True)
            subprocess.run(["scp", "-q", f"{args.ssh}:{REMOTE_DIR}/{tag}.png",
                            str(out / f"{tag}.png")], check=True)
            after = np.array(link.exchange("get_angles"), dtype=float)
            drift = float(np.max(np.abs(after - before)))
            if drift > args.drift_deg:
                raise RuntimeError(f"station {index}: arm moved {drift:.2f} deg during the grab")
            tcp = link.exchange("get_coords")
            q_model = np.radians(SIGNS * before + OFFSETS_DEG)
            T_BF = kin.fk(q_model)
            record = {
                "index": index,
                "label": label,
                "captured_utc": datetime.now(timezone.utc).isoformat(),
                "joints_deg": before.tolist(),
                "joints_model_deg": (SIGNS * before + OFFSETS_DEG).tolist(),
                "tcp_pose_mm_deg": [float(value) for value in tcp],
                "T_BF_m": T_BF.tolist(),
                "image": str((out / f"{tag}.png").relative_to(ROOT)).replace("\\", "/"),
                "drift_deg": drift,
                "set_angles_reply": reply,
            }
            records.append(record)
            print(f"station {index:02d} {label:>8s}: joints {np.round(before, 2).tolist()} "
                  f"drift {drift:.3f} deg", flush=True)
        # Return to the base pose so the arm does not stay at an extreme.
        move_to(link, base, lower_deg, upper_deg, args)
        print("returned to base pose")
    except Exception as error:  # noqa: BLE001
        print(f"ABORT: {error}")
        try:
            print(f"task_stop reply: {link.send('task_stop()\n')!r}")
        except Exception:  # noqa: BLE001
            pass
        return 1
    finally:
        log = out / "poses.jsonl"
        if records:
            log.write_text("\n".join(json.dumps(item, ensure_ascii=False) for item in records) + "\n",
                           encoding="utf-8")
            print(f"wrote {len(records)} stations to {log}")
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
