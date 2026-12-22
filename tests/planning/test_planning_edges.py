"""Configuration validation and feasibility gate edge cases."""

import json
from copy import deepcopy

import numpy as np
import pytest

from viewpoint.planning import ViewpointPlanner, feasibility, load_config
from viewpoint.planning.config import BUNDLED_CONFIG_PATH, mount_transform, validate_config


def test_config_units_and_duplicate_length_keys():
    cfg = json.loads(BUNDLED_CONFIG_PATH.read_text(encoding="utf-8"))
    bad_units = deepcopy(cfg)
    bad_units["units"] = "inch"
    with pytest.raises(ValueError, match="units must be"):
        validate_config(bad_units)

    duplicate = deepcopy(cfg)
    duplicate["camera"]["depth_range_mm"] = [100, 800]
    duplicate["camera"]["depth_range_m"] = [0.1, 0.8]
    with pytest.raises(ValueError, match="Specify only one"):
        validate_config(duplicate)

    duplicate_mm = deepcopy(cfg)
    duplicate_mm["roi"]["food_min_B_mm"] = [1, 2, 3]
    with pytest.raises(ValueError, match="Specify only one"):
        validate_config(duplicate_mm)


def test_mount_transform_uses_legacy_mount_and_rejects_broken_cfg():
    cfg = json.loads(BUNDLED_CONFIG_PATH.read_text(encoding="utf-8"))
    cfg["camera"].pop("T_FC", None)
    cfg["camera"]["mount"] = {"translation_F_m": [0.01, 0.02, 0.03], "rpy_FC_rad": [0.0, 0.0, 0.0]}
    validated = validate_config(cfg)
    np.testing.assert_allclose(
        mount_transform(validated), np.array([[1, 0, 0, 0.01], [0, 1, 0, 0.02], [0, 0, 1, 0.03], [0, 0, 0, 1]])
    )
    legacy_mm = deepcopy(cfg)
    legacy_mm["units"] = "mm"
    legacy_mm["camera"]["mount"]["translation_F"] = [10, 20, 30]
    legacy_mm["camera"].pop("mount", None)
    legacy_mm["camera"]["mount"] = {"translation_F": [10, 20, 30], "rpy_FC_rad": [0, 0, 0]}
    converted = validate_config(legacy_mm)
    np.testing.assert_allclose(converted["camera"]["mount"]["translation_F_m"], [0.01, 0.02, 0.03])


def test_image_margin_defaults_to_rgb_camera():
    cfg = load_config()
    margins = feasibility.image_margin_px(cfg)
    np.testing.assert_allclose(margins, [64.0, 36.0])


def test_tray_threshold_rejects_mismatched_lists():
    cfg = load_config()
    cfg["sampling"]["tray_min_ratio_by_height"] = [0.0]
    with pytest.raises(ValueError, match="one entry per configured height"):
        feasibility.tray_threshold(cfg, 0)


def test_feasibility_gate_reasons():
    cfg = load_config()
    planner = ViewpointPlanner(cfg)
    candidate = next(c for c in planner.iter_candidates(0) if c.precheck.accepted)
    pose = np.array(candidate.T_BC_target)

    far = pose.copy()
    far[:3, 3] += [0.0, 5.0, 0.0]
    assert planner.evaluate_pose(far, 0).reason == "food_out_of_rgb_fov"

    shallow = deepcopy(cfg)
    shallow["camera"]["depth_range_m"] = [0.07, 0.1]
    assert feasibility.check_detailed(shallow, pose, 0)[1] == "depth_range"

    tilted_cfg = deepcopy(cfg)
    tilted_cfg["sampling"]["max_tilt_deg"] = -1
    assert feasibility.check_detailed(tilted_cfg, pose, 0)[1] == "tilt"

    tray_behind = deepcopy(cfg)
    center = pose[:3, 3] - 2.0 * pose[:3, 2]
    tray_behind["roi"]["tray_corners_B"] = [
        (center + pose[:3, 0] * 0.1 + pose[:3, 1] * 0.1).tolist(),
        (center - pose[:3, 0] * 0.1 + pose[:3, 1] * 0.1).tolist(),
        (center - pose[:3, 0] * 0.1 - pose[:3, 1] * 0.1).tolist(),
        (center + pose[:3, 0] * 0.1 - pose[:3, 1] * 0.1).tolist(),
    ]
    assert feasibility.check_detailed(tray_behind, pose, 0)[1] == "tray_behind_camera"

    ratio_cfg = deepcopy(cfg)
    ratio_cfg["sampling"]["tray_min_ratio_by_height"] = [1.0] * len(ratio_cfg["sampling"]["heights_above_tray_m"])
    assert feasibility.check_detailed(ratio_cfg, pose, 0)[1] == "tray_ratio"


def test_load_config_falls_back_to_bundled(monkeypatch, tmp_path):
    import viewpoint.planning.config as module

    monkeypatch.setattr(module, "DEFAULT_CONFIG_PATH", tmp_path / "missing.json")
    assert module.load_config()["units"] == "m_rad"
