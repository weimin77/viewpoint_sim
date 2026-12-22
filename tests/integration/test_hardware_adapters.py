"""Use in-memory SDK replacements, including import paths used on a Raspberry Pi."""

import json
import sys
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from PIL import Image

from viewpoint.perception import pi_grab_color
from viewpoint.robot import __main__ as robot_main
from viewpoint.robot import probe_hardware
from viewpoint.simulation.config import ROOT


@pytest.fixture
def sdk(monkeypatch):
    fake = Mock()
    monkeypatch.setitem(sys.modules, "pyrealsense2", fake)
    pipe = fake.pipeline.return_value
    pipe.start.return_value.get_device.return_value.get_info.return_value = "D405"
    frames = pipe.wait_for_frames.return_value
    fake.align.return_value.process.return_value = frames
    color = frames.get_color_frame.return_value
    depth = frames.get_depth_frame.return_value
    color.get_data.return_value = np.full((3, 4, 3), [25, 50, 75], dtype=np.uint8)
    depth.get_data.return_value = np.full((3, 4), 691, np.uint16)
    depth.get_units.return_value = 0.001
    depth.profile.get_extrinsics_to.return_value = SimpleNamespace(
        rotation=np.eye(3).flatten(), translation=[0.01, 0, 0]
    )
    for frame in (color, depth):
        frame.get_timestamp.return_value = 1234
        video = frame.profile.as_video_stream_profile.return_value
        video.get_intrinsics.return_value = SimpleNamespace(
            width=4, height=3, fx=5, fy=5, ppx=2, ppy=1, model="none", coeffs=[0] * 5
        )
        video.fps.return_value = 30
    return pipe


def test_probe_sdk_metadata(sdk, tmp_path, monkeypatch):
    robot = Mock()
    robot.get_angles.return_value = list(range(6))
    robot.invalid_coords.return_value = [-999] * 6
    monkeypatch.setitem(sys.modules, "pymycobot", SimpleNamespace(ElephantRobot=lambda host, port: robot))
    out = tmp_path / "capture"
    args = ["--robot-host", "mock", "--camera-serial", "offline", "--output", str(out)]
    assert probe_hardware.main(args) == 0
    sdk.stop.assert_called_once()
    robot.stop_client.assert_called_once()
    meta = json.loads((out / "metadata.json").read_text())
    assert meta["camera"]["T_CD"][0][3] == 0.01
    assert meta["robot"]["joint_angles_sdk"] == list(range(6))
    with np.load(out / "rgbd.npz") as arrays:
        assert arrays["depth_aligned_z16"].dtype == np.uint16
        assert arrays["rgb"].shape == (3, 4, 3)
    robot.get_angles.return_value = [np.nan] * 6
    with pytest.raises(RuntimeError, match="invalid joint"):
        probe_hardware.read_joints("mock")
    sdk.wait_for_frames.return_value.get_depth_frame.return_value = None
    with pytest.raises(RuntimeError, match="both RGB"):
        probe_hardware.capture_frames("mock")
    assert sdk.stop.call_count == 2


def test_pi_capture(sdk, tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["grab", "--out", str(tmp_path), "--frames", "2"])
    pi_grab_color.main()
    with Image.open(tmp_path / "frame.png") as image:
        assert image.getpixel((0, 0)) == (75, 50, 25)
    with pytest.raises(RuntimeError, match="no colour"):
        pi_grab_color.grab(4, 3, 0)
    assert sdk.stop.call_count == 2


def test_robot_command_dispatch(monkeypatch, tmp_path, capsys):
    monkeypatch.chdir(tmp_path)
    cfg = json.loads((ROOT / "configs/robot_config.example.json").read_text())
    cfg.update(host="mock", speed=20, axes="XYZ")
    path = tmp_path / "robot.json"
    path.write_text(json.dumps(cfg))
    with pytest.raises(SystemExit):
        robot_main.main(["--execute"])
    execute = Mock()
    monkeypatch.setattr(robot_main, "execute_points", execute)
    assert robot_main.main([]) == 0
    first = json.loads(capsys.readouterr().out.splitlines()[0])
    args = ["--robot-config", str(path), "--point", first["id"]]
    assert robot_main.main(args) == 0
    assert json.loads(capsys.readouterr().out)["pose_frame"] == "controller_base_tcp_mm_deg"
    execute.assert_not_called()
    capture = Mock()
    monkeypatch.setattr(robot_main, "realsense_capture", lambda *args: nullcontext(capture))
    assert robot_main.main([*args, "--execute", "--camera-serial", "mock", "--capture-output", "frames"]) == 0
    execute.assert_called_once()
    arrival = execute.call_args.args[1][0]
    execute.call_args.kwargs["on_capture"](arrival)
    capture.assert_called_once_with(arrival)
