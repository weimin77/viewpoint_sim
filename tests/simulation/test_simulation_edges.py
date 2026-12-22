"""Validation, kinematic execution, and replay control-flow edges."""

import json

import numpy as np
import pytest
from PIL import Image

from viewpoint.calibration.frames import CalibrationError
from viewpoint.simulation import config, execution, replay
from viewpoint.simulation.playback import Abort, Restart


def test_config_file_and_expansion_errors(tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text("[]", encoding="utf-8")
    with pytest.raises(ValueError, match="JSON object"):
        config.load_config(bad)
    bad.write_text(json.dumps({"extends": "other"}), encoding="utf-8")
    with pytest.raises(ValueError, match='extends must be "default"'):
        config.load_config(bad)
    cfg = config.load_config()
    cfg["camera"]["aligned_to_rgb"] = True
    with pytest.raises(ValueError, match="aligned_to_rgb or specify"):
        config.validate_config(cfg)
    cfg = config.load_config()
    cfg["roi"]["tray_z_B_m"] = None
    del cfg["roi"]["tray_z_B_m"]
    cfg["roi"]["tray_corners_B"] = [[0, 0, 0]] * 3
    with pytest.raises(ValueError, match="four finite 3D"):
        config.validate_config(cfg)
    cfg = config.load_config()
    del cfg["roi"]["tray_z_B_m"]
    cfg["roi"]["tray_corners_B"] = [[0, 0, z] for z in (0.0, 0.0, 0.01, 0.01)]
    with pytest.raises(ValueError, match="corner heights"):
        config.validate_config(cfg)


def test_camera_mount_resolution_and_rejections():
    cfg = config.load_config()
    cfg["camera"].pop("mount_matrix_m", None)
    cfg["camera"]["T_FC"] = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    mounted = config.validate_config(cfg)
    assert mounted["camera"]["mount_source"] == "T_FC"
    np.testing.assert_allclose(config.mount_transform(mounted), np.eye(4))

    bad = config.load_config()
    bad["camera"]["T_FC"] = np.diag([1, 1, -1, 1]).tolist()
    bad["camera"].pop("mount_matrix_m", None)
    with pytest.raises(CalibrationError, match="not a proper rigid"):
        config.validate_config(bad)

    matrix_only = config.load_config()
    for key in ("mount_matrix_m", "mount_source", "T_FC", "mount", "hand_eye"):
        matrix_only["camera"].pop(key, None)
    matrix_only["camera"]["mount_matrix_m"] = np.eye(4).tolist()
    resolved = config.validate_config(matrix_only)
    assert resolved["camera"]["mount_source"] == "matrix"

    none = config.load_config()
    for key in ("mount_matrix_m", "T_FC", "mount"):
        none["camera"].pop(key, None)
    with pytest.raises(ValueError, match=r"camera\.hand_eye"):
        config.validate_config(none)


def test_mount_transform_fallbacks_without_expanded_config():
    cfg = {"camera": {"T_FC": np.eye(4).tolist()}}
    np.testing.assert_allclose(config.mount_transform(cfg), np.eye(4))
    legacy = {"camera": {"mount": {"translation_F_m": [1, 2, 3], "rpy_FC_rad": [0, 0, 0]}}}
    np.testing.assert_allclose(config.mount_transform(legacy)[:3, 3], [1, 2, 3])


def test_config_rejects_misc_invalid_values():
    cfg = config.load_config()
    cfg["robot"]["model"] = "other"
    with pytest.raises(ValueError, match="Expected MuJoCo"):
        config.validate_config(cfg)
    cfg = config.load_config()
    cfg["robot"]["joint_mapping"]["verified"] = "yes"
    with pytest.raises(ValueError, match="joint_mapping"):
        config.validate_config(cfg)
    cfg = config.load_config()
    cfg["scene"]["foods"][0]["position_B_m"] = [99.0, 0.0, 0.0]
    with pytest.raises(ValueError, match="outside the ROI"):
        config.validate_config(cfg)
    cfg = config.load_config()
    cfg["sampling"]["heights_above_tray_m"] = []
    cfg["sampling"]["tray_min_ratio_by_height"] = []
    with pytest.raises(ValueError, match="sampling counts"):
        config.validate_config(cfg)
    cfg = config.load_config()
    cfg["sampling"]["heights_above_tray_m"] = [0.1, 0.1]
    cfg["sampling"]["tray_min_ratio_by_height"] = [0.5, 0.5]
    cfg["sampling"]["z_jitter_m"] = 0.2
    with pytest.raises(ValueError, match="height/jitter"):
        config.validate_config(cfg)
    with pytest.raises(ValueError, match="six finite"):
        config.apply_joint_mapping(config.load_config(), [0.0] * 5)
    with pytest.raises(ValueError, match="six finite"):
        config.apply_joint_mapping(config.load_config(), [0.0, 0.0, 0.0, 0.0, 0.0, np.nan])


def test_kinematic_execution_tracks_collisions_and_frames():
    motion = config.load_config()["motion"]
    motion["execution_mode"] = "kinematic"
    frames = []
    seen = []
    stats = execution.kinematic(
        [[0.0] * 6, [0.2] * 6],
        motion,
        set_q=lambda q: seen.append(np.asarray(q).copy()),
        collide=lambda: None,
        on_frame=lambda: frames.append(1),
        sync_every=lambda: 2.0,
    )
    assert stats == {"mode": motion["execution_mode"], "physics_steps": 0, "max_joint_speed_rad_s": 0.0}
    assert seen and len(frames) > 0
    with pytest.raises(RuntimeError, match="Execution aborted"):
        execution.kinematic([[0.0] * 6, [0.1] * 6], motion, set_q=lambda q: None, collide=lambda: "hit: floor")
    calls = []
    result = execution.execute(
        None,  # type: ignore[arg-type]
        None,  # type: ignore[arg-type]
        motion,
        [[0.0] * 6, [0.1] * 6],
        set_q=lambda q: calls.append(1),
        current_q=lambda: np.zeros(6),
        dof_addresses=np.arange(6),
        collide=lambda: None,
    )
    assert result["physics_steps"] == 0 and calls


class _Viewer:
    def __init__(self, running=2):
        self.running = running
        self.syncs = 0

    def is_running(self):
        changed = self.running <= 0
        self.running -= 1
        return not changed

    def sync(self):
        self.syncs += 1


class _World:
    def __init__(self, cfg, gui=False, speed=1.0, viewer_factory=None):
        self.cfg = cfg
        self.cfg["motion"]["execution_mode"] = "kinematic"
        self.mount = np.eye(4)
        self.viewer = _Viewer() if gui else None
        self.q = np.array(cfg["robot"]["home_q_rad"], dtype=float)
        self.speed_source = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def set_q(self, q):
        self.q = np.asarray(q, dtype=float)

    def execute(self, path):
        self.q = np.asarray(path[-1], dtype=float)
        return {"mode": "kinematic"}

    def camera_pose(self):
        return np.eye(4)

    def overview(self):
        return np.full((44, 66, 3), 20, dtype=np.uint8)

    def render(self, pose):
        return np.full((18, 32, 3), 40, dtype=np.uint8), None


def _result(tmp_path, views):
    (tmp_path / "config.json").write_text('{"extends": "default"}')
    (tmp_path / "views.json").write_text(json.dumps(views))
    return tmp_path


def test_replay_handles_missing_controls_abort_restart_and_hold(tmp_path, monkeypatch):
    config_chunks = config.load_config()
    q = config_chunks["robot"]["home_q_rad"]
    goal = list(np.array(q) + 0.02)
    view = dict(id="v0", height_above_tray_m=0.35, path_q_rad=[q, goal])
    root = _result(tmp_path, [view])
    monkeypatch.setattr("viewpoint.simulation.world.World", _World)
    monkeypatch.setattr("viewpoint.simulation.motion.path_free", lambda world, path: True)

    class NoControls:
        def __init__(self, state):
            self.ok = False
            self.error = "no display"

    monkeypatch.setattr(replay, "Controls", NoControls)
    replay.replay(root, gui=True, controls=True, hold_open=False)
    # gui with working viewer and hold_open keeps the window alive only when asked
    replay.replay(root, gui=True, controls=False, hold_open=False)

    calls = {"n": 0}

    def restart_once(world, motion, path, state, edge_duration):
        calls["n"] += 1
        if calls["n"] == 1:
            raise Restart()

    monkeypatch.setattr(replay, "_kinematic_view", restart_once)
    replay.replay(root, gui=False, hold_open=False)
    assert calls["n"] >= 2

    def abort(world, motion, path, state, edge_duration):
        raise Abort()

    monkeypatch.setattr(replay, "_kinematic_view", abort)
    replay.replay(root, gui=False, hold_open=False)


def test_replay_gif_without_frames_and_hold_reset(tmp_path, monkeypatch):
    monkeypatch.setattr("viewpoint.simulation.world.World", _World)
    monkeypatch.setattr("viewpoint.simulation.motion.path_free", lambda world, path: True)
    q = config.load_config()["robot"]["home_q_rad"]
    root = tmp_path / "hold"
    root.mkdir()
    goal = list(np.array(q) + 0.02)
    _result(root, [dict(id="v", height_above_tray_m=0.35, path_q_rad=[q, goal])])

    class Panel:
        def __init__(self, state):
            self.ok = True
            self.closed = False
            self.polls = 0

        def poll(self):
            self.polls += 1

        def close(self):
            self.closed = True

    class FakePlayback:
        def __init__(self, speed=4.0, on_poll=None):
            self.resets = [True, False]
            self.speed = speed
            self.on_poll = on_poll
            self.stop_check = None
            self.quit = False

        def get_speed(self):
            return self.speed

        def start(self, total):
            pass

        def pump(self):
            pass

        def step(self):
            pass

        def at_view(self, index, view_id):
            pass

        def finish(self):
            pass

        def take_reset(self):
            return self.resets.pop(0) if self.resets else False

    panels = []

    def make_panel(state):
        panel = Panel(state)
        panels.append(panel)
        return panel

    monkeypatch.setattr(replay, "Playback", FakePlayback)
    monkeypatch.setattr(replay, "Controls", make_panel)
    monkeypatch.setattr(replay, "_kinematic_view", lambda *args: None)
    replay.replay(root, gui=True, controls=True, hold_open=True)
    assert panels and panels[0].closed and panels[0].polls > 0


def test_replay_points_outside_path_or_gif_shape(tmp_path, monkeypatch):
    monkeypatch.setattr("viewpoint.simulation.world.World", _World)
    monkeypatch.setattr("viewpoint.simulation.motion.path_free", lambda world, path: True)
    q = config.load_config()["robot"]["home_q_rad"]
    goal = list(np.array(q) + 0.02)
    root = _result(tmp_path, [dict(id="v", height_above_tray_m=0.35, path_q_rad=[q, goal])])
    output = tmp_path / "preview.gif"
    replay.replay(root, gif=output)
    with Image.open(output) as image:
        assert image.size == (1000, 440)
