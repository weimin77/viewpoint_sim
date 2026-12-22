"""Exercise collision, calibration and file boundaries without a physical controller."""

import importlib.util
import json
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from PIL import Image

from viewpoint.core.types import SamplingConfig
from viewpoint.planning import config as planning
from viewpoint.simulation import config, motion, replay


def test_bidirectional_detour_and_blocked_path():
    world = SimpleNamespace(
        cfg=config.load_config(),
        kin=SimpleNamespace(lower=-np.ones(2), upper=np.ones(2)),
        collision=lambda q: "occupied" if np.linalg.norm(q) < 0.25 else None,
    )
    start, goal = np.array([-0.7, 0]), np.array([0.7, 0])
    rng = np.random.default_rng(2)
    assert not motion.edge_free(world, start, goal)
    path = motion.plan(world, start, goal, rng)
    assert path and len(path) > 2 and motion.path_free(world, path)
    np.testing.assert_allclose([path[0], path[-1]], [start, goal])
    assert motion.plan(world, start, np.zeros(2), rng) is None
    world.collision = lambda q: "wall" if abs(q[0]) < 0.1 else None
    world.cfg["motion"]["rrt_iterations"] = 10
    assert motion.plan(world, start, goal, rng) is None


@pytest.mark.parametrize(
    ("key", "value", "error"),
    [
        ("units", "inch", "meters"),
        ("robot.joint_mapping.signs", [0] * 6, "joint_mapping"),
        ("camera.depth.fx", 1, "aligned RGB"),
        ("camera.depth_range_m", [2, 1], "depth range"),
        ("roi.food_min_B", [5] * 3, "Food ROI"),
        ("sampling.tray_min_ratio_by_height", [], "threshold"),
        ("sampling.target_per_height", 0, "counts"),
        ("sampling.z_jitter_m", -1, "jitter"),
        ("sampling.x_B_m", [1, 1], "XY range"),
        ("sampling.min_axis_angle_deg", 181, "axis angle"),
        ("postprocess.crop_mode", "wrong", "crop_mode"),
        ("motion.execution_mode", "wrong", "execution mode"),
        ("motion.edge_resolution_rad", 0, "motion settings"),
    ],
)
def test_invalid_simulation_settings(key, value, error):
    cfg = config.load_config()
    *parts, field = key.split(".")
    section = cfg
    for part in parts:
        section = section[part]
    section[field] = value
    with pytest.raises(ValueError, match=error):
        config.validate_config(cfg)


@pytest.mark.parametrize("module", [config, planning])
def test_camera_and_sampling_contract(module):
    cfg = module.load_config()
    assert SamplingConfig.__required_keys__ <= cfg["sampling"].keys()
    cam = cfg["camera"]
    for field, value in (("fx", 0), ("cx", -1)):
        for stream in ("rgb", "depth"):
            cam[stream][field] = value
        with pytest.raises(ValueError, match=r"intrinsics|principal point"):
            module.validate_config(cfg)
        cfg = module.load_config()
        cam = cfg["camera"]
    cam["aligned_to_rgb"] = "yes"
    with pytest.raises(ValueError, match="true or false"):
        module.validate_config(cfg)
    cam["aligned_to_rgb"] = True
    with pytest.raises(ValueError, match="or specify depth"):
        module.validate_config(cfg)
    del cam["aligned_to_rgb"], cam["T_CD"]
    with pytest.raises(ValueError, match=r"Specify camera\.depth"):
        module.validate_config(cfg)


def test_offscreen_preview(tmp_path):
    (tmp_path / "config.json").write_text('{"extends":"default"}')
    views = tmp_path / "views.json"
    gif = tmp_path / "preview.gif"
    views.write_text("[]")
    with pytest.raises(ValueError, match="No accepted views"):
        replay.replay(tmp_path, gif=gif)
    q = config.load_config()["robot"]["home_q_rad"]
    goal = q.copy()
    goal[0] += 0.02
    view = dict(id="preview", height_above_tray_m=0.35, path_q_rad=[q, goal])
    views.write_text(json.dumps([view]))
    replay.replay(tmp_path, gif=gif)
    with Image.open(gif) as image:
        assert image.format == "GIF" and image.n_frames >= 2
        assert image.size == (1000, 440)
    view["path_q_rad"] = []
    views.write_text(json.dumps([view]))
    with pytest.raises(RuntimeError, match="collision revalidation"):
        replay.replay(tmp_path, gui=False)


def test_mesh_conversion_units_and_manifest(tmp_path, monkeypatch):
    asset = SimpleNamespace(upaxis="Y_UP", unitmeter=0.001)
    monkeypatch.setitem(sys.modules, "collada", SimpleNamespace(Collada=lambda _: SimpleNamespace(assetInfo=asset)))
    loader = Mock()
    monkeypatch.setitem(sys.modules, "trimesh", SimpleNamespace(load=loader))
    spec = importlib.util.find_spec("viewpoint.simulation.prepare_robot")
    converter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(converter)
    converter.root = tmp_path
    with pytest.raises(FileNotFoundError):
        converter.main()
    (tmp_path / "arm.dae").touch()
    with pytest.raises(ValueError, match="up axis"):
        converter.main()
    asset.upaxis = "Z_UP"
    mesh = loader.return_value.to_geometry.return_value
    mesh.extents = np.array([1, 2, 3])
    mesh.faces = [(0, 1, 2)]
    mesh.export.side_effect = lambda out: out.write_bytes(b"mesh")
    converter.main()
    mesh.apply_scale.assert_called_once_with(0.001)
    (record,) = json.loads((tmp_path / "mesh_conversion.json").read_text())
    assert record["faces"] == 1 and record["file"] == "arm.obj" and record["unit_to_m"] == 0.001


def test_replay_controls_without_display(monkeypatch):
    from viewpoint.simulation.playback import Controls, Playback

    toolkit = Mock()
    toolkit.Label.side_effect = lambda *args, **kwargs: Mock()
    monkeypatch.setitem(sys.modules, "tkinter", toolkit)
    state = Playback()
    panel = Controls(state)
    assert panel.ok, panel.error
    state.start(3)
    state.at_view(2, "second")
    panel._on_speed("2.5")
    panel._on_speed("bad")
    assert state.get_speed() == 2.5
    panel._toggle()
    assert state.paused
    panel._reset()
    assert state.take_reset() and not state.paused
    state.finish()
    panel.step()
    panel._labels["view"].configure.assert_called_with(text="Finished - 3 views")
    panel._quit()
    assert state.quit
    panel.close()
    assert state.ui is None
    toolkit.Tk.return_value.destroy.assert_called_once()
    panel = Controls(state)
    panel.root.update.side_effect = RuntimeError("window gone")
    panel.poll()
    assert not panel.ok and state.ui is None
    panel.close()


@pytest.mark.parametrize(
    ("section", "field", "value", "error"),
    [
        ("camera", "depth_range_m", [0, 2], "optical depth"),
        ("roi", "margin_m", -0.01, "food ROI"),
        ("sampling", "x_B_m", [1, 0], "increasing"),
        ("sampling", "z_jitter_m", 1, "positive heights"),
        ("sampling", "image_margin_fraction", [0.5, 0], "margins"),
        ("sampling", "reference_up_B", [0, 0, 0], "up vector"),
        ("sampling", "target_per_height", True, "positive integer"),
        ("sampling", "y_B_m", [0, np.inf], "finite"),
        ("arrival", "max_rotation_error_deg", -0.01, "nonnegative"),
    ],
)
def test_planning_input_limits(section, field, value, error):
    cfg = planning.load_config()
    cfg[section][field] = value
    with pytest.raises(ValueError, match=error):
        planning.validate_config(cfg)
