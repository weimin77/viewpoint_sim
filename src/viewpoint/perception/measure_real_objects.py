"""Measure the three printed models on the real board.

Fits the board surface with a quadratic in image coordinates (the D405 depth
field is slightly curved, so a plane leaves 20 mm residuals), extracts the
regions closer than the surface, and reports each model's centre and footprint
on the measured board plane.

    python -m viewpoint.perception.measure_real_objects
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


def main() -> int:
    meta = json.loads((SCENE / "meta.json").read_text(encoding="utf-8"))
    intr = meta["intrinsics"]
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["ppx"], intr["ppy"]
    depth = np.load(SCENE / "depth.npy").astype(np.float64) * float(meta["depth_scale_m"])
    color = np.asarray(Image.open(SCENE / "color.png").convert("RGB"))

    board = json.loads(BOARD.read_text(encoding="utf-8"))
    corners = np.array(board["board_corners_B_mm"]) / 1000.0
    centre_B = np.array(board["board_centre_B_mm"]) / 1000.0
    ex = np.array(board["board_axes_B"]["ex"])
    ey = np.array(board["board_axes_B"]["ey"])
    up = np.array(board["board_axes_B"]["up"])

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

    def ray(u: float, v: float) -> FloatArray:
        return np.asarray(R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0]), dtype=np.float64)

    def on_board(u: float, v: float) -> FloatArray:
        direction = ray(u, v)
        t = ((centre_B - C) @ up) / (direction @ up)
        return np.asarray(C + t * direction, dtype=np.float64)

    mask_image = Image.new("L", (640, 360), 0)
    ImageDraw.Draw(mask_image).polygon(
        [
            (
                fx * (R.T @ (point - C))[0] / (R.T @ (point - C))[2] + cx,
                fy * (R.T @ (point - C))[1] / (R.T @ (point - C))[2] + cy,
            )
            for point in corners
        ],
        fill=255,
    )
    board_mask = np.asarray(mask_image) > 0

    u, v = np.meshgrid(np.arange(640), np.arange(360))
    valid = (depth > 0.05) & board_mask
    uu, vv, zz = u[valid].astype(float), v[valid].astype(float), depth[valid]
    A = np.c_[np.ones(len(uu)), uu, vv, uu * uu, vv * vv, uu * vv]
    coef = np.linalg.lstsq(A, zz, rcond=None)[0]
    residual = np.zeros_like(depth)
    residual[valid] = zz - A @ coef

    above = (residual < -0.012) & valid
    above = ndimage.binary_opening(above, np.ones((3, 3), dtype=bool))
    above = ndimage.binary_closing(above, np.ones((7, 7), dtype=bool))
    labels, count = ndimage.label(above, np.ones((3, 3), dtype=bool))
    sizes = ndimage.sum(above, labels, range(1, count + 1))

    found: list[dict[str, Any]] = []
    for index in np.argsort(sizes)[::-1]:
        if sizes[index] < 1200 or len(found) >= 3:
            continue
        component = labels == (index + 1)
        rows, cols = np.nonzero(component)
        u0, u1 = float(cols.mean()), float(rows.mean())
        centre = on_board(u0, u1)
        footprint = np.array(
            [
                on_board(cols.min(), rows.min()),
                on_board(cols.max(), rows.min()),
                on_board(cols.max(), rows.max()),
                on_board(cols.min(), rows.max()),
            ]
        )
        span_x = (footprint - centre_B) @ ex
        span_y = (footprint - centre_B) @ ey
        height = float(-residual[component].min())
        found.append(
            {
                "pixels": int(sizes[index]),
                "uv": [u0, u1],
                "centre_B_mm": (centre * 1000.0).tolist(),
                "footprint_mm": [
                    float(span_x.max() - span_x.min()) * 1000.0,
                    float(span_y.max() - span_y.min()) * 1000.0,
                ],
                "height_mm": height * 1000.0,
            }
        )
        print(
            f"model {len(found)}: {int(sizes[index])} px uv=({u0:.0f},{u1:.0f}) "
            f"centre {np.round(centre * 1000, 1).tolist()} "
            f"footprint {np.round(found[-1]['footprint_mm'], 0).tolist()} "
            f"height {height * 1000:.0f} mm"
        )

    debug = color.copy()
    debug[above] = [255, 40, 40]
    Image.fromarray(debug).save(SCENE / "segmentation.png")
    (SCENE / "objects.json").write_text(
        json.dumps({"objects": found, "board_centre_B_mm": board["board_centre_B_mm"]}, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"wrote {SCENE / 'objects.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
