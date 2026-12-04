"""Execute a simulation-side Cartesian target on the real robot (supervised L1).

Builds a target flange pose in the workcell frame, solves it with the simulation
IK, checks self/environment collision and plans a joint path, then sends the
endpoint through the guarded controller path and compares the FK-predicted TCP
with the reported one. Optionally grabs a real frame.

    python scripts/execute_sim_target.py --execute --capture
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
from viewpoint_sim.motion import plan  # noqa: E402
from viewpoint_sim.world import World  # noqa: E402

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
    parser.add_argument("--dx", type=float, default=30.0, help="target shift along B x, mm")
    parser.add_argument("--dz", type=float, default=10.0, help="target shift along B z, mm")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--out", default="outputs/closed_loop")
    parser.add_argument("--capture", action="store_true")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    cfg = load_config()
    signs = np.asarray(cfg["robot"]["joint_mapping"]["signs"], dtype=float)
    offsets = np.asarray(cfg["robot"]["joint_mapping"]["offsets_deg"], dtype=float)
    kin = Kinematics(PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                     cfg["robot"]["base_position_B_m"])
    out = Path(args.out).resolve(); out.mkdir(parents=True, exist_ok=True)

    link = Link(args.host)
    link.connect()
    try:
        state = read_state(link)
        if state["enabled"] != 1 or state["moving"] != 0:
            print("ABORT: robot must be enabled and idle")
            return 2
        q_ctrl = state["angles"]
        q_sim = apply_joint_mapping(cfg, q_ctrl)
        with World(cfg) as world:
            start = kin.fk(np.radians(q_sim))
            target = start.copy()
            target[:3, 3] += np.array([args.dx, 0.0, args.dz]) / 1000.0
            print(f"sim flange start  (mm) {np.round(start[:3, 3] * 1000, 2).tolist()}")
            print(f"sim flange target (mm) {np.round(target[:3, 3] * 1000, 2).tolist()}")
            rng = np.random.default_rng(0)
            solutions = world.kin.solve(target, np.radians(q_sim), rng, cfg["robot"])
            chosen = None
            for q, ik in solutions:
                collision = world.collision(q)
                path = None if collision else plan(world, np.radians(q_sim), q,
                                                   np.random.default_rng(1))
                print(f"  IK {np.round(np.degrees(q), 2).tolist()} collision={collision} "
                      f"path={'ok' if path else 'none'}")
                if not collision and path:
                    chosen = (q, ik, path)
                    break
            if chosen is None:
                print("ABORT: no collision-free reachable solution in the simulation")
                return 2
            q_target_sim = np.degrees(chosen[0])
            q_ctrl_target = (q_target_sim - offsets) / signs
            print(f"sim target joints (deg) {np.round(q_target_sim, 2).tolist()}")
            print(f"controller target  (deg) {np.round(q_ctrl_target, 2).tolist()}")
            lower, upper = np.degrees(world.kin.lower), np.degrees(world.kin.upper)
            margin = np.minimum(q_ctrl_target - lower, upper - q_ctrl_target)
            print(f"joint margin {margin.min():.1f} deg, path points {len(chosen[2])}")
            if margin.min() < 8.0:
                print("ABORT: joint margin too small")
                return 2
        if not args.execute:
            print("dry-run: no command sent")
            return 0

        link.send("task_stop()\n")
        sleep(0.5)
        base = np.array(link.exchange("get_angles"), dtype=float)
        q_target_sim = apply_joint_mapping(cfg, base) + (q_target_sim - q_sim)
        q_ctrl_target = (q_target_sim - offsets) / signs
        reply = link.send("set_angles(" + ",".join(f"{value:.3f}" for value in q_ctrl_target)
                          + f",{args.speed})\n")
        print(f"set_angles reply: {reply!r}")
        deadline = monotonic() + 20.0
        stable = None
        while monotonic() < deadline:
            sleep(0.2)
            angles = np.array(link.exchange("get_angles"), dtype=float)
            moving = link.exchange("check_running")
            error = float(np.max(np.abs(angles - q_ctrl_target)))
            if not moving and error <= 0.1:
                stable = stable or monotonic()
                if monotonic() - stable >= 0.4:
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
        predicted = T_BF[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])
        actual = final["tcp"][:3]
        error = predicted - actual
        print(f"achieved joints (deg) {np.round(achieved, 3).tolist()} "
              f"(target error {np.max(np.abs(achieved - q_ctrl_target)):.3f})")
        print(f"predicted TCP {np.round(predicted, 2).tolist()}  actual {np.round(actual, 2).tolist()}")
        print(f"difference {np.round(error, 2).tolist()}  norm {np.linalg.norm(error):.2f} mm")
        mono = mount_transform(cfg)
        camera = (T_BF @ mono)[:3, 3] * 1000.0 + np.array([140.0, 0.0, 0.0])
        print(f"camera optical centre {np.round(camera, 2).tolist()} mm")
        record = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "target_shift_mm": [args.dx, 0.0, args.dz],
            "sim_flange_target_mm": (target[:3, 3] * 1000).tolist(),
            "controller_target_deg": q_ctrl_target.tolist(),
            "achieved_deg": achieved.tolist(),
            "predicted_tcp_mm": predicted.tolist(),
            "reported_tcp_mm": actual.tolist(),
            "tcp_error_mm": error.tolist(),
            "tcp_error_norm_mm": float(np.linalg.norm(error)),
            "camera_optical_centre_mm": camera.tolist(),
        }
        if args.capture:
            tag = "sim_target"
            subprocess.run(["ssh", args.ssh, f"python3 {REMOTE_SCRIPT} --tag {tag} --out {REMOTE_DIR}"],
                           check=True, capture_output=True, text=True, timeout=60)
            local = out / f"{tag}.png"
            subprocess.run(["scp", "-q", f"{args.ssh}:{REMOTE_DIR}/{tag}.png", str(local)],
                           check=True, timeout=60)
            record["image"] = str(local.relative_to(ROOT)).replace("\\", "/")
        (out / "sim_target.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
        print(f"wrote {out / 'sim_target.json'}")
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
