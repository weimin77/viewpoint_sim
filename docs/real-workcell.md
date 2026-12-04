# Real workcell

The lab workcell is a 300 x 225 mm chessboard taped to the table with three
printed models on it (a fish, a corn cob and a brown strip). The simulation was
aligned to it on 2026-12-04 so planned viewpoints can be executed on the real
robot.

## Measured geometry (controller base frame, mm)

| Item | Value |
|---|---|
| Board centre | (414.0, 42.9, -2.8) |
| Board origin (first inner corner) | (509.5, 183.5, -2.4) |
| Board corners | (521.6, 196.4), (531.2, -103.5), (306.3, -110.6), (296.8, 189.2) |
| Board attitude | level, yaw about -88 deg (board x runs along -Y) |
| Fish centre | (249.8, -19.1) |
| Corn centre | (307.4, 166.7) |
| Brown strip centre | (327.5, 73.3) |

The board pose comes from `cv2.solvePnP` on the 11x8 inner corners with the
calibrated `T_FC` and URDF forward kinematics (reprojection 0.09 px). The model
centres come from a quadratic fit of the depth field followed by connected
components of the points closer than the surface; heights are approximate
because the D405 depth field is curved by roughly 15 mm across the board.

## Reproducing the scene config

1. Capture colour and depth at a pose that sees the board:
   `ssh pi405 "python3 ~/realsense_ws/src/capture_snapshot.py --width 640 --height 360 --tag real_board"`
2. Fetch `_color.png`, `_depth.npy` and `_meta.json` into `outputs/real_scene*`.
3. Detect the board and write `outputs/real_scene_clean/board_measure.json`
   (the `board_pose` helper of `scripts/solve_handeye.py`, run under WSL).
4. `python scripts/measure_real_objects.py` writes `objects.json`.
5. `python scripts/make_real_board_config.py` writes `configs/real_board.json`.
6. `python -m viewpoint_sim check --config configs/real_board.json` must report
   no home collision, then `python -m viewpoint_sim run --config
   configs/real_board.json --headless --output outputs/real_board_plan`.

The oven is disabled and the tray is the board footprint; sampling heights are
0.40-0.50 m so the food ROI stays inside the camera frustum.

## Executing a plan on the real robot

`scripts/real_capture_run.py --views <dir> --execute --out <dir>` reads
`views.json`, converts each planned joint vector with the inverse joint mapping,
moves through the guarded station handshake, grabs one frame per view and
returns to the start pose. The first run (six views, 2026-12-04) confirmed every
station within 0.045 deg; the planned flange poses matched the real robot to
0.05 mm and 0.05 deg, and the FK-predicted TCP matched the controller to
0.04 mm. Artefacts are in `outputs/real_run_board/`.
