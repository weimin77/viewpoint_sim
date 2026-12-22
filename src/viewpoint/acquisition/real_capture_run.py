"""Execute a simulation capture result on the real robot and record D405 frames.

Reads ``views.json`` from a completed simulation run, converts each view's
planned joint vector to controller joints with the inverse joint mapping, moves
the arm through the guarded L1 path and grabs one real frame per view.

    python -m viewpoint.acquisition.real_capture_run --views outputs/calib_bind_check --limit 3 --dry-run
    python -m viewpoint.acquisition.real_capture_run --views outputs/calib_bind_check --execute
"""

from __future__ import annotations

import argparse
import json
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.acquisition.real_capture import RemoteCapture
from viewpoint.robot.robot_link import Link, command_station
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import load_config
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from collections.abc import Sequence

ROOT = Path.cwd()

REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"


def main(argv: Sequence[str] | None = None) -> int:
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
    signs = np.asarray(cfg["robot"]["joint_mapping"]["signs"], dtype=np.float64)
    offsets = np.asarray(cfg["robot"]["joint_mapping"]["offsets_deg"], dtype=np.float64)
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
        q_model = np.degrees(np.array(view["q_target_rad"], dtype=np.float64))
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
        start = np.array(link.exchange("get_angles"), dtype=np.float64)
        for view in views:
            q_model = np.degrees(np.array(view["q_target_rad"], dtype=np.float64))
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
            tcp = np.array(link.exchange("get_coords"), dtype=np.float64)
            tag = view["id"]
            print(
                f"STATION COMPLETE {tag}: error {ack['error_deg']:.3f} deg after {ack['samples']} samples", flush=True
            )
            local = RemoteCapture(args.ssh, REMOTE_SCRIPT, REMOTE_DIR, Path(session)).grab(tag)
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
    except Exception as error:
        print(f"ABORT: {error}")
        try:
            reply = link.send("task_stop()\n")
            print(f"task_stop reply: {reply!r}")
        except Exception as stop_error:
            print(f"Unable to confirm task_stop: {stop_error}")
        return 1
    finally:
        (Path(session) / "run.json").write_text(
            json.dumps(
                {
                    "timestamp_utc": datetime.now(UTC).isoformat(),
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
