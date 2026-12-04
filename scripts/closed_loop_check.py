"""Minimal sim-to-real closed-loop check.

Takes a small target displacement in *simulation* joint space, converts it to
controller joint angles with the inverse joint mapping, sends it through the
guarded L1 path and compares the predicted controller TCP position with the
reported one. Optionally captures a real frame at the target.

    python scripts/closed_loop_check.py --execute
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
from viewpoint_sim.config import (ROOT as PACKAGE_ROOT, apply_joint_mapping,  # noqa: E402
                                  load_config, mount_transform)
from viewpoint_sim.kinematics import Kinematics  # noqa: E402

DELTA_SIM_DEG = np.array([3.0, 2.0, 0.0, 0.0, 2.0, 0.0])
REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"


def read_state(link):
    return {
        "enabled": link.exchange("state_check"),
        "moving": link.exchange("check_running"),
        "angles": np.array(link.exchange("get_angles"), dtype=float),
        "tcp": np.array(link.exchange("get_coords"), dtype=float),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--ssh", default="pi405")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--settle-deg", type=float, default=0.1)
    parser.add_argument("--settle-hold", type=float, default=0.4)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--margin-deg", type=float, default=8.0)
    parser.add_argument("--out", default="outputs/closed_loop")
    parser.add_argument("--capture", action="store_true", help="Grab a real frame at the target")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    cfg = load_config()
    signs = np.asarray(cfg["robot"]["joint_mapping"]["signs"], dtype=float)
    offsets = np.asarray(cfg["robot"]["joint_mapping"]["offsets_deg"], dtype=float)
    kin = Kinematics(PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                     cfg["robot"]["base_position_B_m"])
    mount = mount_transform(cfg)
    lower_deg, upper_deg = np.degrees(kin.lower), np.degrees(kin.upper)
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)

    link = Link(args.host)
    link.connect()
    try:
        state = read_state(link)
        print(f"enabled={state['enabled']} moving={state['moving']} "
              f"joints={np.round(state['angles'], 3).tolist()}")
        if state["enabled"] != 1 or state["moving"] != 0:
            print("ABORT: robot must be enabled and idle")
            return 2
        q_ctrl = state["angles"]
        q_sim = apply_joint_mapping(cfg, q_ctrl)
        q_sim_target = q_sim + DELTA_SIM_DEG
        q_ctrl_target = (q_sim_target - offsets) / signs
        margin = np.minimum(q_ctrl_target - lower_deg, upper_deg - q_ctrl_target)
        print(f"sim target    {np.round(q_sim_target, 3).tolist()}")
        print(f"controller    {np.round(q_ctrl_target, 3).tolist()}  margin {margin.min():.1f} deg")
        if margin.min() < args.margin_deg:
            print("ABORT: joint margin too small")
            return 2
        if not args.execute:
            print("dry-run: no command sent")
            return 0

        link.send("task_stop()\n")
        sleep(0.5)
        q_ctrl = np.array(link.exchange("get_angles"), dtype=float)
        q_sim_target = apply_joint_mapping(cfg, q_ctrl) + DELTA_SIM_DEG
        q_ctrl_target = (q_sim_target - offsets) / signs
        reply = link.send("set_angles(" + ",".join(f"{v:.3f}" for v in q_ctrl_target)
                          + f",{args.speed})\n")
        print(f"set_angles reply: {reply!r}")
        deadline = monotonic() + args.timeout
        stable = None
        while monotonic() < deadline:
            sleep(0.15)
            angles = np.array(link.exchange("get_angles"), dtype=float)
            moving = link.exchange("check_running")
            error = float(np.max(np.abs(angles - q_ctrl_target)))
            if not moving and error <= args.settle_deg:
                stable = stable or monotonic()
                if monotonic() - stable >= args.settle_hold:
                    break
            else:
                stable = None
        else:
            link.send("task_stop()\n")
            print("ABORT: settle timeout")
            return 1

        final = read_state(link)
        achieved = final["angles"]
        q_sim_final = apply_joint_mapping(cfg, achieved)
        T_BF = kin.fk(np.radians(q_sim_final))
        predicted_tcp = T_BF[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])
        actual_tcp = final["tcp"][:3]
        error_mm = predicted_tcp - actual_tcp
        print(f"achieved joints {np.round(achieved, 3).tolist()} (target error "
              f"{np.max(np.abs(achieved - q_ctrl_target)):.3f} deg)")
        print(f"predicted TCP (base, mm) {np.round(predicted_tcp, 2).tolist()}")
        print(f"reported  TCP (base, mm) {np.round(actual_tcp, 2).tolist()}")
        print(f"difference (mm) {np.round(error_mm, 2).tolist()}  norm {np.linalg.norm(error_mm):.2f}")
        camera = (T_BF @ mount)[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])
        print(f"camera optical centre (base, mm) {np.round(camera, 2).tolist()}")

        record = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "sim_target_deg": q_sim_target.tolist(),
            "controller_target_deg": q_ctrl_target.tolist(),
            "achieved_deg": achieved.tolist(),
            "predicted_tcp_mm": predicted_tcp.tolist(),
            "reported_tcp_mm": actual_tcp.tolist(),
            "tcp_error_mm": error_mm.tolist(),
            "tcp_error_norm_mm": float(np.linalg.norm(error_mm)),
            "camera_optical_centre_mm": camera.tolist(),
        }
        if args.capture:
            tag = "closed_loop"
            subprocess.run(["ssh", args.ssh, f"python3 {REMOTE_SCRIPT} --tag {tag} --out {REMOTE_DIR}"],
                           check=True, capture_output=True, text=True, timeout=60)
            local = out / f"{tag}.png"
            subprocess.run(["scp", "-q", f"{args.ssh}:{REMOTE_DIR}/{tag}.png", str(local)],
                           check=True, timeout=60)
            record["image"] = str(local.relative_to(ROOT)).replace("\\", "/")
            print(f"captured {record['image']}")
        (out / "closed_loop.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        print(f"wrote {out / 'closed_loop.json'}")
        return 0
    except Exception as error:  # noqa: BLE001
        print(f"ERROR: {error}")
        try:
            print(f"task_stop reply: {link.send('task_stop()\n')!r}")
        except Exception:  # noqa: BLE001
            pass
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
