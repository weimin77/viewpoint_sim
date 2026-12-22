"""Rank joint-sign hypotheses and fit the controller base / tool transforms.

Reads the read-only pose log produced by ``-m viewpoint.calibration.record_robot_poses`` and
writes a report next to it. It never connects to the robot.

    python -m viewpoint.calibration.analyze_robot_poses --poses outputs/robot_poses/poses.jsonl
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from viewpoint.calibration.mapping import (
    ROTATION_WEIGHT_MM_PER_DEG,
    refine_joint_offsets,
    search_joint_signs,
    summarize,
    tcp_matrix,
)
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import load_config
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from collections.abc import Sequence

    from viewpoint.core.types import FloatArray, Record

ROOT = Path.cwd()


def load_poses(path: Path) -> tuple[list[Record], FloatArray, list[FloatArray]]:
    records = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.strip():
            records.append(json.loads(line))
    if len(records) < 3:
        raise SystemExit(f"Need at least 3 poses for a fit; {path} has {len(records)}")
    joints = np.array([record["joints_deg"] for record in records], dtype=np.float64)
    poses = [tcp_matrix(record["tcp_pose_mm_deg"]) for record in records]
    return records, joints, poses


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--poses", default="outputs/robot_poses/poses.jsonl")
    parser.add_argument("--out", default=None, help="Report path; defaults next to the poses file")
    parser.add_argument("--offsets", action="store_true", help="Also fit six joint offsets (diagnostic)")
    parser.add_argument("--top", type=int, default=8)
    args = parser.parse_args(argv)

    records, joints, poses = load_poses(args.poses)
    cfg = load_config()
    kin = Kinematics(
        PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"]
    )
    print(f"Poses: {len(records)}  joints: {joints.shape[1]}")
    print("Searching 64 joint-sign combinations ...", flush=True)
    results = search_joint_signs(kin, joints, poses)
    print("\nRanking (sign order J1..J6, '+' keeps the controller sign):")
    print(f"{'signs':>6} {'pos_rms_mm':>11} {'rot_rms_deg':>12} {'score':>10}")
    for row in summarize(results, top=args.top):
        print(
            f"{row['signs']:>6} {row['position_rms_mm']:>11.3f} {row['rotation_rms_deg']:>12.4f} {row['score']:>10.3f}"
        )
    best = results[0]
    runner_up = results[1]
    print(
        f"\nBest : {''.join('+' if value > 0 else '-' for value in best['signs'])}  "
        f"({best['position_rms_mm']:.3f} mm, {best['rotation_rms_deg']:.4f} deg)"
    )
    print(
        f"Next : {''.join('+' if value > 0 else '-' for value in runner_up['signs'])}  "
        f"({runner_up['position_rms_mm']:.3f} mm, {runner_up['rotation_rms_deg']:.4f} deg)"
    )
    print(f"Margin: {runner_up['score'] / max(best['score'], 1e-9):.1f}x")

    report = {
        "poses_file": str(args.poses),
        "pose_count": len(records),
        "ranking": [{**row} for row in summarize(results, top=args.top)],
        "best": best,
        "runner_up": runner_up,
        "margin": float(runner_up["score"] / max(best["score"], 1e-9)),
        "rotation_weight_mm_per_deg": ROTATION_WEIGHT_MM_PER_DEG,
    }
    if args.offsets:
        print("\nRefining six joint offsets for the best signs (diagnostic) ...", flush=True)
        refined = refine_joint_offsets(kin, joints, poses, best["signs"])
        report["refined_offsets"] = refined
        print("Offsets (deg): " + " ".join(f"{value:8.3f}" for value in refined["offsets_deg"]))
        print(f"Residual: {refined['position_rms_mm']:.3f} mm, {refined['rotation_rms_deg']:.4f} deg")

    output = Path(args.out) if args.out else Path(args.poses).with_name("mapping_report.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("\nPer-pose residual of the best fit:")
    for index, item in enumerate(best["per_pose"], start=1):
        print(f"  pose {index}: {item['position_mm']:7.3f} mm  {item['rotation_deg']:8.4f} deg")
    print("\nT_ctrl<-model_base:")
    for row in np.array(best["T_ctrl_model_base"]):
        print("  " + " ".join(f"{value:12.6f}" for value in row))
    print("T_flange<-TCP:")
    for row in np.array(best["T_flange_tcp"]):
        print("  " + " ".join(f"{value:12.6f}" for value in row))
    print(f"\nReport: {output}")
    if best["position_rms_mm"] > 1.0 or best["rotation_rms_deg"] > 0.3:
        print(
            "WARNING: residual is above the 1 mm / 0.3 deg working target; "
            "the assumed model (signs + rigid base + rigid tool) is incomplete."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
