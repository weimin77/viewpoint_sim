"""Solve the eye-in-hand transform from FK poses and chessboard images (OpenCV).

Run inside WSL/Linux with OpenCV; it reads ``outputs/handeye_fk/poses.jsonl``,
detects the GP340 board (11x8 inner corners, 25 mm), solves PnP per frame and
calls ``cv2.calibrateHandEye`` with the URDF flange poses. The result is
``T_flange<-camera`` in metres, which is what the simulator's ``camera.mount``
needs.

    wsl -d Ubuntu -- python3 -m viewpoint.calibration.solve_handeye --repo .
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence

    from viewpoint.core.types import FloatArray, Record

K = np.array(
    [[327.52133178710938, 0.0, 321.96060180664062], [0.0, 327.20755004882812, 183.80570983886719], [0.0, 0.0, 1.0]]
)
D = np.array(
    [-0.054894818153379668, 0.058412428037192536, 0.0005481575373340378, 0.00051662141319277967, -0.019599618205280066]
)
PATTERN = (11, 8)
SQUARE_MM = 25.0
OBJECT = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
OBJECT[:, :2] = np.mgrid[0 : PATTERN[0], 0 : PATTERN[1]].T.reshape(-1, 2) * SQUARE_MM


def board_pose(image_path: Path, preview: Path | None = None) -> tuple[FloatArray, FloatArray, float] | None:
    image = cv2.imread(str(image_path))
    if image is None:
        raise RuntimeError(f"cannot read {image_path}")
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(gray, PATTERN, flags=cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
        found, corners = cv2.findChessboardCorners(
            gray, PATTERN, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        )
    if not found:
        return None
    corners = cv2.cornerSubPix(
        gray, corners, (9, 9), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)
    )
    ok, rvec, tvec = cv2.solvePnP(OBJECT, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    projected, _ = cv2.projectPoints(OBJECT, rvec, tvec, K, D)
    reprojection = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - corners.reshape(-1, 2)) ** 2, axis=1))))
    if preview:
        cv2.drawChessboardCorners(image, PATTERN, corners, found)
        cv2.imwrite(str(preview), image)
    rotation, _ = cv2.Rodrigues(rvec)
    return np.asarray(rotation, dtype=np.float64), np.asarray(tvec, dtype=np.float64).reshape(3), reprojection


def board_spread(
    X: FloatArray, records: list[Record], board_poses: list[tuple[FloatArray, FloatArray]]
) -> tuple[float, float]:
    """Spread of the board pose in the base frame when the same X is applied."""
    positions, rotations = [], []
    for record, (rotation, translation) in zip(records, board_poses, strict=False):
        flange = np.array(record["T_BF_m"])
        board = np.eye(4)
        board[:3, :3] = rotation
        board[:3, 3] = translation / 1000.0
        predicted = flange @ X @ board
        positions.append(predicted[:3, 3])
        rotations.append(predicted[:3, :3])
    mean = np.mean(positions, axis=0)
    position_rms = float(np.sqrt(np.mean([np.sum((p - mean) ** 2) for p in positions])) * 1000)
    angle = []
    for rotation in rotations:
        relative = rotations[0].T @ rotation
        angle.append(np.degrees(np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1))))
    return position_rms, float(np.sqrt(np.mean(np.square(angle))))


def solve(
    records: list[Record], images: dict[int, Path], method: int = cv2.CALIB_HAND_EYE_PARK
) -> tuple[FloatArray, list[float]]:
    boards = []
    for record in records:
        pose = board_pose(images[record["index"]])
        if pose is None:
            raise RuntimeError(f"board not detected in pose {record['index']}")
        boards.append(pose)
    rotations_g2b, translations_g2b, rotations_t2c, translations_t2c = [], [], [], []
    for record, (rotation, translation, _) in zip(records, boards, strict=False):
        flange = np.array(record["T_BF_m"])
        rotations_g2b.append(flange[:3, :3])
        translations_g2b.append(flange[:3, 3] * 1000.0)
        rotations_t2c.append(rotation)
        translations_t2c.append(translation)
    rotation_x, translation_x = cv2.calibrateHandEye(
        rotations_g2b, translations_g2b, rotations_t2c, translations_t2c, method=method
    )
    transform = np.eye(4)
    transform[:3, :3] = rotation_x
    transform[:3, 3] = translation_x.reshape(3) / 1000.0
    return transform, [item[2] for item in boards]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", default=".")
    parser.add_argument("--poses", default="outputs/handeye_fk/poses.jsonl")
    args = parser.parse_args(argv)
    repo = Path(args.repo)
    records = [
        json.loads(line) for line in (repo / args.poses).read_text(encoding="utf-8").splitlines() if line.strip()
    ]
    if len(records) < 6:
        raise SystemExit(f"need at least 6 stations, found {len(records)}")
    images = {record["index"]: repo / record["image"] for record in records}
    preview = repo / "outputs/handeye_fk/detected"
    preview.mkdir(parents=True, exist_ok=True)
    detected = []
    for record in records:
        pose = board_pose(images[record["index"]], preview / f"pose_{record['index']:02d}.png")
        if pose is None:
            raise RuntimeError(f"board not detected in pose {record['index']}")
        detected.append((pose[0], pose[1]))

    transform, reprojections = solve(records, images)
    position_rms, rotation_rms = board_spread(transform, records, detected)
    print("T_flange<-camera (mm):")
    for row in transform:
        print("  " + " ".join(f"{value:12.6f}" for value in row))
    print(f"board reprojection RMS: {np.mean(reprojections):.4f} px")
    print(f"board-in-base consistency: {position_rms:.3f} mm, {rotation_rms:.4f} deg")

    result = {
        "T_flange_camera_m": transform.tolist(),
        "source": "cv2.calibrateHandEye(PARK) with URDF FK flange poses",
        "stations": len(records),
        "mean_reprojection_px": float(np.mean(reprojections)),
        "board_position_rms_mm": position_rms,
        "board_rotation_rms_deg": rotation_rms,
        "intrinsics": {"K": K.tolist(), "D": D.reshape(-1).tolist(), "pattern": list(PATTERN), "square_mm": SQUARE_MM},
    }
    output = repo / "outputs/handeye_fk/handeye_fk.json"
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
