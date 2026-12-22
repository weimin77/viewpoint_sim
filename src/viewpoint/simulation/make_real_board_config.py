"""Build configs/real_board.json from the measured board and model boxes.

The measurement artefacts live under outputs/real_scene_clean and
outputs/real_scene_models; see docs/real-workcell.md.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path.cwd()
BOARD = ROOT / "outputs" / "real_scene_clean" / "board_measure.json"
OBJECTS = ROOT / "outputs" / "real_scene_models" / "objects.json"
OUT = ROOT / "configs" / "real_board.json"


def main() -> int:
    cfg = json.loads((Path(__file__).resolve().parents[1] / "configs" / "default.json").read_text(encoding="utf-8"))
    board = json.loads(BOARD.read_text(encoding="utf-8"))
    objects = json.loads(OBJECTS.read_text(encoding="utf-8"))["objects"]
    if len(objects) != 3:
        raise SystemExit(f"expected three measured models, found {len(objects)}")

    cfg["description"] = (
        "Real workcell measured 2026-12-04: a 300x225 mm chessboard on the lab table with three "
        "printed models. The oven is disabled, the tray is the board footprint and the foods are "
        "the measured model boxes; heights are approximate because the D405 depth field is curved."
    )
    cfg["scene"]["oven"]["enabled"] = False
    cfg["scene"]["table"] = {"position_B_m": [0.274, 0.043, -0.055], "size_m": [0.9, 0.8, 0.1]}
    cfg["scene"]["tray"] = {
        "position_B_m": [0.274, 0.043, -0.0088],
        "size_m": [0.234, 0.307, 0.012],
        "lip_height_m": 0.0,
    }

    names = ("food_A_fish", "food_B_corn", "food_C_brown")
    colours = ([0.72, 0.76, 0.70, 1], [0.9, 0.75, 0.25, 1], [0.45, 0.28, 0.18, 1])
    heights = (0.050, 0.045, 0.035)
    foods = []
    for name, colour, height, item in zip(names, colours, heights, objects, strict=False):
        centre = item["centre_B_mm"]
        footprint = item["footprint_mm"]
        # the footprint is expressed on the board axes, about 88 deg from B; cap the
        # box at 120 mm because the pixel bounding box also catches shadows
        size = [min(max(footprint), 120.0) / 1000.0, min(min(footprint), 120.0) / 1000.0, height]
        foods.append(
            {
                "name": name,
                "shape": "box",
                "position_B_m": [centre[0] / 1000.0, centre[1] / 1000.0, -0.0028 + height / 2],
                "size_m": size,
                "rgba": colour,
            }
        )
    cfg["scene"]["foods"] = foods

    low = [min(food["position_B_m"][axis] - food["size_m"][axis] / 2 for food in foods) - 0.01 for axis in range(3)]
    high = [max(food["position_B_m"][axis] + food["size_m"][axis] / 2 for food in foods) + 0.01 for axis in range(3)]
    cfg["roi"]["food_min_B"] = low
    cfg["roi"]["food_max_B"] = high
    cfg["roi"]["tray_corners_B"] = board["board_corners_B_mm"]
    cfg["roi"]["tray_z_B_m"] = -0.0028
    cfg["roi"]["teach_timestamp"] = "2026-12-04T21:45:55+08:00"
    cfg["sampling"] = {"x_B_m": [0.16, 0.39], "y_B_m": [-0.11, 0.20], "heights_above_tray_m": [0.28, 0.33, 0.38]}
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
