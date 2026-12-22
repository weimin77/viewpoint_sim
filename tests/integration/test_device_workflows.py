"""Offline device workflows. No TCP, SSH or USB transport is used."""

import json
from pathlib import Path
from time import monotonic, sleep
from unittest.mock import Mock

import numpy as np
import pytest
from PIL import Image

from viewpoint.acquisition import real_capture, real_capture_run, real_run
from viewpoint.calibration import auto_handeye_series, capture_handeye_pose
from viewpoint.robot import closed_loop_check, execute_sim_target, joint_step, robot_link, telemetry
from viewpoint.simulation.config import load_config
from viewpoint.simulation.world import World


class LoopbackController:
    """Acknowledge the requested position and expose it through both read APIs."""

    def __init__(self):
        r = load_config()["robot"]
        mapping = r["joint_mapping"]
        self.joints = ((np.degrees(r["home_q_rad"]) - mapping["offsets_deg"]) / mapping["signs"]).tolist()
        self.commands = []
        self.enabled = True
        self.closed = False
        self.moving = False

    def connect(self):
        self.closed = False

    def close(self):
        self.closed = True

    def exchange(self, name):
        return {
            "get_coords": [100, 0, 300, 0, 90, 0],
            "get_angles": list(self.joints),
            "state_check": int(self.enabled),
            "check_running": int(self.moving),
        }[name]

    def read(self):
        return dict(
            enabled=self.enabled, moving=self.moving, joints_deg=list(self.joints), tcp_pose=self.exchange("get_coords")
        )

    def command(self, text):
        self.commands.append(text.strip())
        if text.startswith("set_angles("):
            values = text.strip().removeprefix("set_angles(").removesuffix(")").split(",")
            assert len(values) == 7
            self.joints = list(map(float, values[:6]))
        return "[ok]"

    send = command


@pytest.fixture
def rig(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    device = LoopbackController()

    def capture(remote, tag):
        path = remote.output / (tag + ".png")
        Image.new("RGB", (8, 6), "navy").save(path)
        return path

    monkeypatch.setattr(real_capture.RemoteCapture, "grab", capture)
    for module in (auto_handeye_series, closed_loop_check, execute_sim_target, joint_step, real_capture_run):
        monkeypatch.setattr(module, "Link", lambda host: device)
        monkeypatch.setattr(module, "ROOT", tmp_path)
    monkeypatch.setattr(capture_handeye_pose, "ROOT", tmp_path)
    monkeypatch.setattr(capture_handeye_pose, "RoboFlowTelemetry", lambda host: device)
    return device


@pytest.mark.parametrize(
    "module,options",
    [
        (joint_step, ["--joint", "1", "--delta", "1"]),
        (closed_loop_check, ["--capture"]),
        (execute_sim_target, ["--capture", "--dx", "1", "--dz", "1"]),
    ],
)
def test_guarded_motion(rig, module, options):
    assert module.main(options) == 0
    assert not rig.commands
    assert module.main([*options, "--execute"]) == 0
    assert rig.closed and any(c.startswith("set_angles(") for c in rig.commands)
    rig.enabled = False
    moves = len(rig.commands)
    assert module.main([*options, "--execute"]) != 0
    assert not any(c.startswith("set_angles(") for c in rig.commands[moves:])


def test_handeye_acquisition(rig, tmp_path, monkeypatch):
    out = tmp_path / "poses"
    args = ["--out", str(out)]
    monkeypatch.setattr(auto_handeye_series, "STATIONS", [(1, None, 0), (2, 0, 1)])
    assert auto_handeye_series.main(args) == 0
    assert not rig.commands
    assert auto_handeye_series.main([*args, "--settle-hold", "0", "--execute"]) == 0
    log = out / "poses.jsonl"
    records = [json.loads(s) for s in log.read_text().splitlines()]
    assert [r["index"] for r in records] == [1, 2]
    for r in records:
        assert Path(r["image"]).is_file()
        np.testing.assert_allclose(r["T_BF_m"][3], [0, 0, 0, 1])
    assert capture_handeye_pose.main([*args, "--index", "2"]) == 0
    assert len(log.read_text().splitlines()) == 2
    before = rig.read()
    rig.read = Mock(side_effect=[before, {**before, "joints_deg": [90.0] * 6}])
    assert capture_handeye_pose.main([*args, "--index", "3"]) == 2
    assert len(log.read_text().splitlines()) == 2


def test_execution_from_saved_views(rig, tmp_path):
    cfg = load_config()
    q = cfg["robot"]["home_q_rad"]
    views = [{"id": f"v{i}", "q_target_rad": q} for i in range(2)]
    (tmp_path / "views.json").write_text(json.dumps(views))
    args = ["--views", ".", "--out", "export"]
    assert real_capture_run.main(args) == 0
    assert not rig.commands
    assert real_capture_run.main([*args, "--limit", "1", "--execute"]) == 0
    report = json.loads(Path("export/run.json").read_text())
    assert len(report["records"]) == 1
    assert Path(report["records"][0]["image"]).exists()
    rig.enabled = False
    assert real_capture_run.main([*args, "--execute"]) == 1
    assert rig.commands[-1] == "task_stop()"


def test_interleaved_capture_and_abort(rig, tmp_path, monkeypatch):
    cfg = load_config()
    runner = real_run.RealRunner(cfg, rig, "offline", "/fake.py", tmp_path, speed=200, hold_s=0, poll_s=0.001)
    with World(cfg) as world:
        target = {"id": "pose1", "q_target_rad": world.q.tolist(), "T_BF_target": world.flange_pose().tolist()}
        with pytest.raises(real_run.RealRunError, match="begin"):
            runner.execute_view(target, world)
        runner.begin(tmp_path, 1)
        entry = runner.execute_view(target, world)
        assert runner.image().startswith(b"\xff\xd8")
        assert Path(entry["image"]).is_file()
        runner.finish()
        assert runner.snapshot()["status"] == "complete"
        assert json.loads(Path("real_run.json").read_text())["records"] == [entry]
        runner.begin(tmp_path, 1)
        monkeypatch.setattr(runner, "_capture", Mock(side_effect=OSError("camera disconnected")))
        with pytest.raises(OSError, match="disconnected"):
            runner.execute_view(target, world)
        assert runner.snapshot()["status"] == "failed"
        assert rig.commands[-1] == "task_stop()"
        rig.moving = True
        with pytest.raises(real_run.RealRunError, match="idle"):
            runner.begin(tmp_path, 1)
        runner.close()


def test_single_shot_status(rig, tmp_path):
    capture = real_capture.RealCapture("offline", "script", output=tmp_path)
    capture.set_frame(b"previous")
    assert capture.image() == b"previous"
    capture.start()
    deadline = monotonic() + 3
    while capture.status()["busy"] and monotonic() < deadline:
        sleep(0.01)
    assert capture.status()["ok"] and capture.image().startswith(b"\xff\xd8")
    capture.remote.grab_jpeg = Mock(side_effect=TimeoutError("offline"))
    capture._run()
    assert not capture.status()["ok"] and "offline" in capture.status()["message"]


def test_link_protocol(monkeypatch):
    sock = Mock()
    monkeypatch.setattr(robot_link.socket, "create_connection", Mock(return_value=sock))
    link = robot_link.Link("offline")
    with pytest.raises(robot_link.RobotLinkError):
        link.exchange("get_angles")
    link.connect()
    sock.recv.side_effect = [b"get_angles:[0,1,", b"2,3,4,5]", b"state_check:1", b"[ok]", b""]
    assert link.exchange("get_angles") == list(range(6))
    assert link.exchange("state_check") == 1
    assert link.send("status") == "[ok]"
    with pytest.raises(robot_link.RobotLinkError, match="incomplete"):
        link.exchange("get_coords")
    link.close()
    sock.close.assert_called_once()


def test_command_replies(monkeypatch):
    sock = Mock()
    connect = Mock(side_effect=[OSError("unavailable"), sock])
    monkeypatch.setattr(telemetry.socket, "create_connection", connect)
    source = telemetry.RoboFlowTelemetry("first,second")
    sock.recv.side_effect = [b"status", b"[ok]", b"bad[error]", b""]
    assert source.command("query") == "status[ok]"
    assert source.host == "second"
    for _ in range(2):
        with pytest.raises(telemetry.TelemetryProtocolError):
            source.command("query")
    source.close()
    sock.close.assert_called_once()


def test_live_twin_updates_from_read_only_feedback(rig):
    twin = telemetry.LiveTwin(load_config(), rig, interval=0.05, stale_after=5)
    try:
        deadline = monotonic() + 15
        while twin.image() is None and monotonic() < deadline:
            sleep(0.02)
        assert twin.snapshot()["status"] == "live", twin.snapshot()
        assert twin.image().startswith(b"\xff\xd8")
        original = twin.image()
        twin.move_camera("top", 0, 0)
        while twin.image() == original and monotonic() < deadline:
            sleep(0.02)
        assert twin.image() != original
        twin.move_camera("rotate", 0.2, 0.1)
        with pytest.raises(ValueError):
            twin.move_camera("rotate", 2, 0)
        assert not rig.commands
    finally:
        twin.close()
    assert rig.closed and not twin.thread.is_alive()


def test_measure_depth_scene(rig, tmp_path, monkeypatch):
    from viewpoint.perception import measure_real_objects, segment_real_models

    intr = dict(fx=500, fy=500, ppx=320, ppy=180)
    Path("meta.json").write_text(json.dumps(dict(intrinsics=intr, depth_scale_m=0.001)))
    depth = np.full((360, 640), 500, np.uint16)
    depth[135:195, 280:345] = 450
    np.save("depth.npy", depth)
    Image.new("RGB", (640, 360), "navy").save("color.png")
    board = dict(
        board_centre_B_mm=[0, 0, 500],
        board_corners_B_mm=[[-160, -100, 500], [160, -100, 500], [160, 100, 500], [-160, 100, 500]],
        board_axes_B=dict(ex=[1, 0, 0], ey=[0, 1, 0], up=[0, 0, -1]),
    )
    Path("board.json").write_text(json.dumps(board))
    for mod in (measure_real_objects, segment_real_models):
        monkeypatch.setattr(mod, "SCENE", tmp_path)
        monkeypatch.setattr(mod, "BOARD", tmp_path / "board.json")
        monkeypatch.setattr(mod, "Link", lambda host: rig)
        monkeypatch.setattr(mod, "mount_transform", lambda cfg: np.eye(4))
        kin = Mock()
        kin.fk.return_value = np.eye(4)
        monkeypatch.setattr(mod, "Kinematics", Mock(return_value=kin))
        assert mod.main() == 0
        objects = json.loads(Path("objects.json").read_text())["objects"]
        assert len(objects) == 1 and objects[0]["pixels"] > 3000
        assert Path("segmentation.png").exists()
        if mod is segment_real_models:
            assert objects[0]["height_mm"] == pytest.approx(50, abs=0.1)
    assert segment_real_models.ransac_plane(np.empty((0, 3)), 0.004) is None
    assert not rig.commands


@pytest.mark.parametrize(
    ("reply", "reason"),
    [
        (b"", "Incomplete"),
        (b"get_coords:[]", "Unexpected"),
        (b"state_check:" + b" " * 4085, "Oversized"),
    ],
)
def test_partial_feedback_discards_connection(monkeypatch, reply, reason):
    sock = Mock()
    sock.recv.return_value = reply
    connect = Mock(side_effect=[sock, OSError("offline")])
    monkeypatch.setattr(telemetry.socket, "create_connection", connect)
    source = telemetry.RoboFlowTelemetry("simulated")
    with pytest.raises(telemetry.TelemetryProtocolError, match=reason):
        source.read()
    sock.close.assert_called_once()
    with pytest.raises(OSError, match="No RoboFlow host"):
        source.read()
    assert connect.call_count == 2
