"""Diagnose whether the FK flange motions match the board motions seen by the camera."""

from __future__ import annotations

import itertools
import json
from pathlib import Path
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray


def angle_deg(rotation: FloatArray) -> float:
    trace = float(np.trace(rotation))
    return float(np.degrees(np.arccos(np.clip((trace - 1.0) / 2.0, -1.0, 1.0))))


REPO = Path(".")
K = np.array(
    [[327.52133178710938, 0.0, 321.96060180664062], [0.0, 327.20755004882812, 183.80570983886719], [0.0, 0.0, 1.0]]
)
D = np.array(
    [-0.054894818153379668, 0.058412428037192536, 0.0005481575373340378, 0.00051662141319277967, -0.019599618205280066]
)
OBJECT = np.zeros((88, 3), np.float32)
OBJECT[:, :2] = np.mgrid[0:11, 0:8].T.reshape(-1, 2) * 25.0


def board(image_path: Path) -> tuple[FloatArray, FloatArray] | None:
    image = cv2.imread(str(image_path))
    if image is None:
        return None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, (11, 8), flags=cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        return None
    corners = cv2.cornerSubPix(
        gray, corners, (9, 9), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)
    )
    ok, rvec, tvec = cv2.solvePnP(OBJECT, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    rotation, _ = cv2.Rodrigues(rvec)
    return np.asarray(rotation, dtype=np.float64), np.asarray(tvec, dtype=np.float64).reshape(3)


def main() -> None:
    records = [
        json.loads(line) for line in (REPO / "outputs/handeye_fk/poses.jsonl").read_text().splitlines() if line.strip()
    ]
    boards = []
    flanges = []
    for record in records:
        pose = board(REPO / record["image"])
        if pose is None:
            print(f"pose {record['index']:02d}: board NOT detected")
            continue
        boards.append(pose)
        flanges.append(np.array(record["T_BF_m"]))
        print(f"pose {record['index']:02d}: detected, tvec={np.round(pose[1], 1)}")
    print(f"\ndetected {len(boards)}/{len(records)}")

    diffs = []
    for i, j in itertools.combinations(range(len(boards)), 2):
        a = angle_deg(flanges[i][:3, :3].T @ flanges[j][:3, :3])
        b = angle_deg(boards[i][0].T @ boards[j][0])
        diffs.append(a - b)
        if abs(a - b) > 0.5:
            print(f"pair {i + 1}-{j + 1}: flange {a:7.2f}  board {b:7.2f}  diff {a - b:7.2f}")
    diff = np.array(diffs)
    print(
        f"\nrelative-angle diff: mean {diff.mean():.3f} deg, rms {np.sqrt(np.mean(diff**2)):.3f} deg, "
        f"max {np.abs(diff).max():.3f}"
    )
    print("flange z axes (base frame):")
    for index, flange in enumerate(flanges):
        print(f"  {index + 1:02d}: {np.round(flange[:3, 2], 3)}")


if __name__ == "__main__":
    main()
