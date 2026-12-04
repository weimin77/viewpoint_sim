"""Capture one hand-eye station: read joints, grab a frame, record the FK pose.

The controller is only read. The image is grabbed on the Raspberry Pi by
``scripts/pi_grab_color.py``. Joints are read before and after the grab; if the
arm moved the station is rejected so a frame is never paired with a stale pose.

    python scripts/capture_handeye_pose.py --index 1
"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from viewpoint_sim.config import ROOT as PACKAGE_ROOT, load_config  # noqa: E402
from viewpoint_sim.kinematics import Kinematics  # noqa: E402
from viewpoint_sim.telemetry import RobotDisabledError, RoboFlowTelemetry  # noqa: E402

SIGNS = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
OFFSETS_DEG = np.array([0.0, 90.0, 0.0, 90.0, 0.0, 0.0])
REMOTE_DIR = "~/realsense_ws/data/handeye_fk"
REMOTE_SCRIPT = "/home/pi/realsense_ws/src/pi_grab_color.py"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--index", type=int, required=True)
    parser.add_argument("--out", default="outputs/handeye_fk")
    parser.add_argument("--ssh", default="pi405")
    parser.add_argument("--settle-deg", type=float, default=0.2)
    args = parser.parse_args(argv)

    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    tag = f"pose_{args.index:02d}"
    source = RoboFlowTelemetry(args.host)
    try:
        try:
            before = source.read()
        except RobotDisabledError:
            print("Robot is disabled: leave manual mode so the servos are enabled, "
                  "then hold the pose and retry.")
            return 3
        subprocess.run(["ssh", args.ssh,
                        f"python3 {REMOTE_SCRIPT} --tag {tag} --out {REMOTE_DIR}"],
                       check=True, capture_output=True, text=True)
        subprocess.run(["scp", "-q", f"{args.ssh}:{REMOTE_DIR}/{tag}.png",
                        str(out / f"{tag}.png")], check=True)
        try:
            after = source.read()
        except RobotDisabledError:
            print(f"REJECTED {tag}: robot was disabled during the grab.")
            (out / f"{tag}.png").unlink(missing_ok=True)
            return 3
    finally:
        source.close()
    drift = float(np.max(np.abs(np.array(after["joints_deg"]) - np.array(before["joints_deg"]))))
    if drift > args.settle_deg:
        print(f"REJECTED {tag}: arm moved {drift:.2f} deg during the grab; hold still and retry")
        (out / f"{tag}.png").unlink(missing_ok=True)
        return 2

    cfg = load_config()
    kin = Kinematics(PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                     cfg["robot"]["base_position_B_m"])
    q_model = np.radians(SIGNS * np.array(before["joints_deg"]) + OFFSETS_DEG)
    T_BF = kin.fk(q_model)
    record = {
        "index": args.index,
        "captured_utc": datetime.now(timezone.utc).isoformat(),
        "joints_deg": [float(value) for value in before["joints_deg"]],
        "joints_model_deg": (SIGNS * np.array(before["joints_deg"]) + OFFSETS_DEG).tolist(),
        "tcp_pose_mm_deg": [float(value) for value in before["tcp_pose"]],
        "T_BF_m": T_BF.tolist(),
        "image": str((out / f"{tag}.png").relative_to(ROOT)).replace("\\", "/"),
        "drift_deg": drift,
    }
    log = out / "poses.jsonl"
    records = []
    if log.exists():
        records = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()
                   if line.strip()]
    records = [item for item in records if item["index"] != args.index]
    records.append(record)
    records.sort(key=lambda item: item["index"])
    log.write_text("\n".join(json.dumps(item, ensure_ascii=False) for item in records) + "\n",
                   encoding="utf-8")
    print(f"RECORDED {tag}: drift {drift:.3f} deg, image {record['image']}")
    print("flange (B, mm): " + " ".join(f"{value:8.1f}" for value in T_BF[:3, 3] * 1000))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
