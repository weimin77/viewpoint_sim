"""Execute a simulation capture result on the real robot and record D405 frames.

Reads ``views.json`` from a completed simulation run, converts each view's
planned joint vector to controller joints with the inverse joint mapping, moves
the arm through the guarded L1 path and grabs one real frame per view.

    python -m viewpoint.acquisition.real_capture_run --views outputs/calib_bind_check --limit 3 --dry-run
    python -m viewpoint.acquisition.real_capture_run --views outputs/calib_bind_check --execute
"""

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

ROOT = Path.cwd()

from viewpoint.robot.robot_link import Link, command_station
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import load_config
from viewpoint.simulation.kinematics import Kinematics

REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--views", required=True, help="Completed simulation result directory")
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--ssh", default="pi405")
    parser.add_argument("--limit", type=int, default=0, help="Use only the first N views")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--settle-deg", type=float, default=0.1)
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--margin-deg", type=float, default=8.0)
    parser.add_argument("--out", default=None)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    if args.speed < 100:
        parser.error("speed below 100 crawls; use >= 100")

    cfg = load_config()
    signs = np.asarray(cfg["robot"]["joint_mapping"]["signs"], dtype=float)
    offsets = np.asarray(cfg["robot"]["joint_mapping"]["offsets_deg"], dtype=float)
    kin = Kinematics(
        PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"]
    )
    lower, upper = np.degrees(kin.lower), np.degrees(kin.upper)

    views_file = Path(args.views) / "views.json"
    views = json.loads(views_file.read_text(encoding="utf-8"))
    if args.limit:
        views = views[: args.limit]
    if not views:
        raise SystemExit("no accepted views in that result")
    session = str(Path(args.out or Path("outputs") / f"real_run_{datetime.now().strftime('%Y%m%d_%H%M%S')}").resolve())

    print(f"{len(views)} view(s) from {views_file}")
    previous = None
    for view in views:
        q_model = np.degrees(np.array(view["q_target_rad"], dtype=float))
        q_ctrl = (q_model - offsets) / signs
        margin = np.minimum(q_ctrl - lower, upper - q_ctrl).min()
        step = "—" if previous is None else f"{np.max(np.abs(q_ctrl - previous)):.1f}"
        print(f"  {view['id']}: margin {margin:5.1f} deg, step from previous {step:>6s} deg")
        previous = q_ctrl
    if args.dry_run or not args.execute:
        print("dry-run: no command sent (use --execute to run)")
        return 0

    Path(session).mkdir(parents=True, exist_ok=True)
    link = Link(args.host)
    link.connect()
    records = []
    try:
        start = np.array(link.exchange("get_angles"), dtype=float)
        for view in views:
            q_model = np.degrees(np.array(view["q_target_rad"], dtype=float))
            q_ctrl = (q_model - offsets) / signs
            print(f"{view['id']}: moving", flush=True)
            ack = command_station(
                link,
                q_ctrl,
                speed=args.speed,
                lower=lower,
                upper=upper,
                margin_deg=args.margin_deg,
                tolerance_deg=args.settle_deg,
                timeout_s=args.timeout,
            )
            tcp = np.array(link.exchange("get_coords"), dtype=float)
            tag = view["id"]
            print(
                f"STATION COMPLETE {tag}: error {ack['error_deg']:.3f} deg after {ack['samples']} samples", flush=True
            )
            subprocess.run(
                ["ssh", args.ssh, f"python3 {REMOTE_SCRIPT} --tag {tag} --out {REMOTE_DIR}"],
                check=True,
                capture_output=True,
                text=True,
                timeout=60,
            )
            local = Path(session) / f"{tag}.png"
            subprocess.run(["scp", "-q", f"{args.ssh}:{REMOTE_DIR}/{tag}.png", str(local)], check=True, timeout=60)
            records.append(
                {
                    "id": tag,
                    "target_deg": q_ctrl.tolist(),
                    "achieved_deg": ack["achieved_deg"],
                    "error_deg": ack["error_deg"],
                    "samples": ack["samples"],
                    "settle_s": ack["settle_s"],
                    "tcp_mm_deg": tcp.tolist(),
                    "image": str(local.resolve().relative_to(ROOT.resolve())).replace("\\", "/"),
                    "sim_target_T_BC": view.get("T_BC_target"),
                }
            )
        print("returning to the start pose")
        command_station(
            link,
            start,
            speed=args.speed,
            lower=lower,
            upper=upper,
            margin_deg=args.margin_deg,
            tolerance_deg=args.settle_deg,
            timeout_s=args.timeout,
        )
    except Exception as error:  # noqa: BLE001
        print(f"ABORT: {error}")
        try:
            reply = link.send("task_stop()\n")
            print(f"task_stop reply: {reply!r}")
        except Exception:  # noqa: BLE001
            pass
        return 1
    finally:
        (Path(session) / "run.json").write_text(
            json.dumps(
                {
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "views_source": str(views_file),
                    "records": records,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        print(f"wrote {Path(session) / 'run.json'}")
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
