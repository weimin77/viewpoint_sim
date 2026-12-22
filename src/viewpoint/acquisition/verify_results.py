"""Read exports back and revalidate camera geometry, joint paths, and labels."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from viewpoint.core.geometry import angle_deg
from viewpoint.simulation.config import load_config
from viewpoint.simulation.feasibility import check as feasibility_check
from viewpoint.simulation.motion import path_free
from viewpoint.simulation.world import World


def verify(root: str | Path) -> None:
    root = Path(root)
    cfg = load_config(root / "config.json")
    views = json.loads((root / "views.json").read_text())
    s = json.loads((root / "summary.json").read_text())
    if not (s["engine"] == "mujoco" and s["robot_model"] == "myCobot Pro 630"):
        raise ValueError("Unexpected engine or robot model")
    if len(views) != s["accepted_total"]:
        raise ValueError("Accepted view count mismatch")
    axes: list[tuple[int, np.typing.NDArray[np.float64]]] = []
    with World(cfg) as w:
        for v in views:
            if not path_free(w, v["path_q_rad"]):
                raise ValueError(f"{v['id']}: Path is in collision")
            w.set_q(v["q_actual_rad"])
            T = np.array(v["T_BC_actual"])
            np.testing.assert_allclose(T, w.camera_pose(), atol=1e-9)
            np.testing.assert_allclose(np.array(v["T_BF_actual"]) @ v["T_FC"], T, atol=1e-9)
            target = np.array(v["T_BC_target"])
            if not (np.linalg.norm(T[:3, 3] - target[:3, 3]) < cfg["robot"]["ik_position_tolerance_m"]):
                raise ValueError(f"{v['id']}: Position exceeds IK tolerance")
            if not (abs(v["z_jitter_m"]) <= cfg["sampling"]["z_jitter_m"] + 1e-12):
                raise ValueError(f"{v['id']}: Height jitter out of range")
            if not (
                abs(target[2, 3] - cfg["roi"]["tray_z_B_m"] - v["base_height_above_tray_m"] - v["z_jitter_m"]) < 1e-10
            ):
                raise ValueError(f"{v['id']}: Inconsistent target height")
            # The achieved height is the base plus the realised offset; this catches
            # a planner that records the base height and silently drops the jitter.
            if not (abs(v["height_above_tray_m"] - v["base_height_above_tray_m"] - v["z_jitter_m"]) < 1e-12):
                raise ValueError(f"{v['id']}: Recorded height omits jitter")
            if not (abs(v["height_above_tray_m"] - (v["T_BC_target"][2][3] - cfg["roi"]["tray_z_B_m"])) < 1e-09):
                raise ValueError(f"{v['id']}: Camera height mismatch")
            if feasibility_check(cfg, T, v["height_index"])[1] is not None:
                raise ValueError(f"{v['id']}: Infeasible camera pose")
            for i, a in axes:
                compare = cfg["sampling"]["deduplicate_across_heights"] or i == v["height_index"]
                if compare and not (angle_deg(T[:3, 2], a) >= cfg["sampling"]["min_axis_angle_deg"] - 1e-06):
                    raise ValueError(f"{v['id']}: Insufficient axis separation")
            axes.append((v["height_index"], T[:3, 2]))
            f = root / v["id"]
            mask = np.array(Image.open(f / "instance.png"))
            rgb = np.array(Image.open(f / "rgb.png"))
            depth = np.array(Image.open(f / "depth_mm.png"))
            if not (mask.shape == rgb.shape[:2] == depth.shape):
                raise ValueError(f"{v['id']}: Image dimensions differ")
            if not (np.array_equal(mask > 0, np.array(Image.open(f / "food_mask.png")) > 0)):
                raise ValueError(f"{v['id']}: Food mask disagrees with instance labels")
            if v.get("crop_error"):
                if not (cfg["postprocess"]["crop_mode"] == "tray_roi"):
                    raise ValueError(f"{v['id']}: Unexpected crop mode")
                if v["crop_error"] not in ("invalid_crop_bounds", "crop_would_remove_visible_food"):
                    raise ValueError(f"{v['id']}: Unknown crop failure")
                if not (not list(f.glob("crop_*.png")) and v["crop_bbox_xyxy"] is None):
                    raise ValueError(f"{v['id']}: Unexpected crop files or bounds")
            elif cfg["postprocess"]["crop_mode"] == "none":
                if not (not list(f.glob("crop_*.png")) and v["crop_bbox_xyxy"] is None):
                    raise ValueError(f"{v['id']}: Unexpected crop files or bounds")
            else:
                x0, y0, x1, y1 = v["crop_bbox_xyxy"]
                for name in ["rgb", "depth_mm", "instance", "food_mask"]:
                    np.testing.assert_array_equal(
                        np.array(Image.open(f / ("crop_" + name + ".png"))),
                        np.array(Image.open(f / (name + ".png")))[y0:y1, x0:x1],
                    )
            if cfg["motion"]["execution_mode"] == "position_control" and not (v["execution"]["physics_steps"] > 0):
                raise ValueError(f"{v['id']}: No physics steps recorded")
    print(
        f"PASS: {len(views)} MuJoCo captures verified; "
        "joint paths, optical poses, image alignment, jitter and crop mode."
    )


if __name__ == "__main__":
    verify(sys.argv[1] if len(sys.argv) > 1 else "outputs/demo")
