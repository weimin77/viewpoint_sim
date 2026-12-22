"""Calibration regression tests with known transforms and offline samples."""

import json
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from viewpoint.calibration import analyze_robot_poses, diagnose_handeye, record_robot_poses, solve_handeye
from viewpoint.calibration.frames import format_frame_report, frame_report
from viewpoint.robot.telemetry import RobotDisabledError
from viewpoint.simulation.config import ROOT, load_config
from viewpoint.simulation.kinematics import Kinematics


def test_recorder_recovers_and_ignores_repeated_samples(monkeypatch, tmp_path):
    source = Mock()
    stationary = dict(enabled=True, moving=False, joints_deg=[1] * 6, tcp_pose=[0] * 6)
    moved = {**stationary, "joints_deg": [20] * 6}
    source.read.side_effect = [
        RobotDisabledError("off"),
        OSError("lost"),
        {**stationary, "enabled": False},
        {**stationary, "moving": True},
        stationary,
        stationary,
        moved,
        moved,
        KeyboardInterrupt(),
    ]
    monkeypatch.setattr(record_robot_poses, "RoboFlowTelemetry", lambda hosts: source)
    monkeypatch.setattr(record_robot_poses, "monotonic_wait", lambda seconds: None)
    path = tmp_path / "samples.jsonl"
    args = ["--out", str(path), "--max-poses", "2", "--settle", "0"]
    assert record_robot_poses.main(args) == 0
    source.close.assert_called_once()
    entries = [json.loads(x) for x in path.read_text().splitlines()]
    assert [entry["joints_deg"][0] for entry in entries] == [1, 20]
    assert record_robot_poses.main(args) == 0
    assert len(path.read_text().splitlines()) == 2
    with pytest.raises(SystemExit):
        record_robot_poses.main(["--interval", "0"])


def test_identify_signs_with_synthetic_controller(tmp_path):
    robot = load_config()["robot"]
    kin = Kinematics(ROOT / robot["urdf"], robot["flange_link"], robot["base_position_B_m"])
    signs = np.array([1, -1, 1, -1, 1, 1])
    rows = []
    for q in np.random.default_rng(58).uniform(-55, 55, (12, 6)):
        t = kin.fk(np.radians(q * signs))
        tcp = [*(t[:3, 3] * 1000), *Rotation.from_matrix(t[:3, :3]).as_euler("xyz", degrees=True)]
        rows.append(json.dumps(dict(joints_deg=q.tolist(), tcp_pose_mm_deg=tcp)))
    poses = tmp_path / "poses.jsonl"
    poses.write_text("\n".join(rows))
    assert analyze_robot_poses.main(["--poses", str(poses), "--offsets"]) == 0
    result = json.loads((tmp_path / "mapping_report.json").read_text())
    assert result["pose_count"] == len(rows)
    assert result["best"]["position_rms_mm"] < 1e-4
    assert result["best"]["rotation_rms_deg"] < 1e-4
    np.testing.assert_array_equal(result["best"]["signs"], signs)
    config = tmp_path / "handeye.json"
    config.write_text(
        json.dumps(
            {
                "extends": "default",
                "camera": {"hand_eye": {"T_tcp_camera_mm": np.eye(4).tolist()}},
                "robot": {"base": {"T_model_base_controller_base_mm": np.eye(4).tolist()}},
            }
        )
    )
    report = frame_report(config, joints_deg=[0.0] * 6, controller_tcp=[0.0] * 6)
    assert "flange" in format_frame_report(report).lower()


def test_chessboard_detection(tmp_path):
    y, x = np.indices((11, 14))
    grid = ((x + y) % 2) * 255
    grid[[0, -1], :] = 255
    grid[:, [0, -1]] = 255
    image = tmp_path / "board.png"
    assert cv2.imwrite(str(image), np.repeat(np.repeat(grid.astype(np.uint8), 36, 0), 36, 1))
    preview = tmp_path / "preview.png"
    pose = solve_handeye.board_pose(image, preview)
    assert preview.exists() and pose is not None
    np.testing.assert_allclose(np.linalg.det(pose[0]), 1, atol=1e-6)
    assert pose[1][2] > 0 and np.isfinite(pose[2])
    assert diagnose_handeye.board(image) is not None
    assert cv2.imwrite(str(image), np.zeros((120, 160), np.uint8))
    assert solve_handeye.board_pose(image) is None
    assert diagnose_handeye.board(image) is None


def test_handeye_recovers_known_mount(monkeypatch, tmp_path, capsys):
    folder = tmp_path / "outputs/handeye_fk"
    folder.mkdir(parents=True)
    expected = np.eye(4)
    expected[:3, :3] = Rotation.from_euler("xyz", [0.15, -0.20, 0.05]).as_matrix()
    expected[:3, 3] = [0.02, -0.04, 0.06]
    boards = {}
    rows = []
    for i, rotation in enumerate(Rotation.random(10, random_state=30)):
        flange = np.eye(4)
        flange[:3, :3] = rotation.as_matrix()
        flange[:3, 3] = [0.02 * i, 0.3, 0.4]
        pose = np.linalg.inv(flange @ expected)
        name = f"{i}.png"
        boards[name] = (pose[:3, :3], pose[:3, 3] * 1000)
        rows.append(json.dumps(dict(index=i, image=name, T_BF_m=flange.tolist())))
    (folder / "poses.jsonl").write_text("\n".join(rows))
    monkeypatch.setattr(solve_handeye, "board_pose", lambda path, preview=None: (*boards[path.name], 0.01))
    assert solve_handeye.main(["--repo", str(tmp_path)]) == 0
    result = json.loads((folder / "handeye_fk.json").read_text())
    np.testing.assert_allclose(result["T_flange_camera_m"], expected, atol=1e-8)
    assert result["board_position_rms_mm"] < 1e-6
    monkeypatch.setattr(diagnose_handeye, "REPO", tmp_path)
    monkeypatch.setattr(diagnose_handeye, "board", lambda path: boards[path.name])
    diagnose_handeye.main()
    assert "detected 10/10" in capsys.readouterr().out
    monkeypatch.setattr(solve_handeye, "board_pose", lambda *args: None)
    with pytest.raises(RuntimeError, match="not detected in pose 0"):
        solve_handeye.main(["--repo", str(tmp_path)])
