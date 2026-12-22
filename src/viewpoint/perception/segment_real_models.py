"""Locate the printed models on the board from one RGB-D frame.

The board plane is fitted with RANSAC on the depth points inside the projected
board polygon, which removes any depth bias that defeated absolute-height
thresholds. Points more than 8 mm above that plane are clustered into models and
reported in the workcell frame.

    python -m viewpoint.perception.segment_real_models
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

from viewpoint.robot.robot_link import Link, read_state
from viewpoint.simulation.config import ROOT as PACKAGE_ROOT
from viewpoint.simulation.config import apply_joint_mapping, load_config, mount_transform
from viewpoint.simulation.kinematics import Kinematics

if TYPE_CHECKING:
    from typing import Any

    from viewpoint.core.types import FloatArray

ROOT = Path.cwd()

SCENE = ROOT / "outputs" / "real_scene_models"
BOARD = ROOT / "outputs" / "real_scene_clean" / "board_measure.json"


def ransac_plane(
    points: FloatArray, threshold: float, iterations: int = 400, seed: int = 0
) -> tuple[int, FloatArray, FloatArray] | None:
    if len(points) < 3:
        return None
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iterations):
        sample = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        distance = np.abs((points - sample[0]) @ normal)
        inliers = distance < threshold
        if best is None or inliers.sum() > best[0]:
            best = (int(inliers.sum()), sample[0].copy(), normal.copy())
    return best


def main() -> int:
    meta = json.loads((SCENE / "meta.json").read_text(encoding="utf-8"))
    intr = meta["intrinsics"]
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["ppx"], intr["ppy"]
    scale = float(meta["depth_scale_m"])
    depth = np.load(SCENE / "depth.npy").astype(np.float64) * scale
    color = np.asarray(Image.open(SCENE / "color.png").convert("RGB"), dtype=np.uint8)

    board = json.loads(BOARD.read_text(encoding="utf-8"))
    corners_B = np.array(board["board_corners_B_mm"]) / 1000.0
    _centre_B = np.array(board["board_centre_B_mm"]) / 1000.0
    ex = np.array(board["board_axes_B"]["ex"])
    ey = np.array(board["board_axes_B"]["ey"])
    _up = np.array(board["board_axes_B"]["up"])

    cfg = load_config()
    kin = Kinematics(
        PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"]
    )
    link = Link("10.12.94.245")
    link.connect()
    try:
        state = read_state(link)
    finally:
        link.close()
    T_BC = kin.fk(np.radians(apply_joint_mapping(cfg, state["angles"]))) @ mount_transform(cfg)
    R, C = T_BC[:3, :3], T_BC[:3, 3]

    def project(point_B: FloatArray) -> tuple[float, float]:
        p = R.T @ (point_B - C)
        return (fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy)

    mask_image = Image.new("L", (640, 360), 0)
    ImageDraw.Draw(mask_image).polygon([project(point) for point in corners_B], fill=255)
    board_mask = np.asarray(mask_image) > 0

    u, v = np.meshgrid(np.arange(640), np.arange(360))
    valid = (depth > 0.05) & board_mask
    z = depth[valid]
    points = np.stack([(u[valid] - cx) / fx * z, (v[valid] - cy) / fy * z, z], axis=1)
    points_B = points @ R.T + C
    print(f"board-region points {int(valid.sum())}")

    best = ransac_plane(points_B, 0.004)
    if best is None:
        raise SystemExit("plane fit failed")
    inliers, origin, normal = best
    # Refine the plane through the inlier centroid, keeping the camera side positive.
    surface = points_B[np.abs((points_B - origin) @ normal) < 0.004]
    origin = surface.mean(axis=0)
    centered = surface - origin
    _, axes = np.linalg.eigh(centered.T @ centered)
    normal = axes[:, 0]
    if normal @ (C - origin) < 0:
        normal = -normal
    signed = (points_B - origin) @ normal
    print(
        f"plane inliers {inliers} of {len(points_B)} "
        f"({100.0 * inliers / len(points_B):.1f}%), normal {np.round(normal, 4).tolist()}"
    )

    height = np.zeros_like(depth)
    height[valid] = signed
    above = (height > 0.008) & valid
    above = ndimage.binary_opening(above, np.ones((3, 3), dtype=bool))
    labels, count = ndimage.label(above, np.ones((3, 3), dtype=bool))
    sizes = ndimage.sum(above, labels, range(1, count + 1))
    found: list[dict[str, Any]] = []
    for index in np.argsort(sizes)[::-1]:
        if sizes[index] < 1200 or len(found) >= 3:
            continue
        component = labels == (index + 1)
        component_points = points_B[component[valid]]
        low, high = component_points.min(axis=0), component_points.max(axis=0)
        centre = (low + high) / 2.0
        extent_x = float((high - low) @ ex)
        extent_y = float((high - low) @ ey)
        found.append(
            {
                "pixels": int(sizes[index]),
                "centre_B_mm": (centre * 1000.0).tolist(),
                "height_mm": float(signed[component[valid]].max() * 1000.0),
                "size_B_mm": ((high - low) * 1000.0).tolist(),
                "footprint_B_mm": [extent_x * 1000.0, extent_y * 1000.0],
            }
        )
        print(
            f"model {len(found)}: {int(sizes[index])} px "
            f"centre {np.round(centre * 1000, 1).tolist()} "
            f"height {found[-1]['height_mm']:.0f} mm "
            f"size {np.round((high - low) * 1000, 0).tolist()}"
        )

    debug = color.copy()
    debug[above] = [255, 40, 40]
    Image.fromarray(debug).save(SCENE / "segmentation.png")
    result = {
        "objects": found,
        "board_centre_B_mm": board["board_centre_B_mm"],
        "plane_normal_B": normal.tolist(),
        "plane_offset_m": float(origin @ normal),
        "camera_B_mm": (C * 1000.0).tolist(),
    }
    (SCENE / "objects.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {SCENE / 'objects.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
