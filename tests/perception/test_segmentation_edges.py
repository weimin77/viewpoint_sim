"""Validation and fallback branches of the D405 segmentation pipeline."""

import json
from pathlib import Path

import numpy as np
import pytest

from viewpoint.perception import food_mask


def test_load_config_rejects_inverted_depth_range(tmp_path):
    config = food_mask.load_config()
    config["segmentation"]["depth_range_mm"] = [500, 100]
    path = tmp_path / "config.json"
    path.write_text(json.dumps(config), encoding="utf-8")
    with pytest.raises(ValueError, match="depth_range_mm"):
        food_mask.load_config(path)


def test_fit_plane_requires_enough_points_and_a_facing_plane():
    with pytest.raises(ValueError, match="有效深度点不足"):
        food_mask.fit_plane(np.zeros((50, 3)))
    y, z = np.mgrid[0:20, 0:20]
    vertical = np.column_stack((np.zeros(400), y.ravel() * 5.0, z.ravel() * 5.0 + 300.0))
    with pytest.raises(ValueError, match="朝向相机"):
        food_mask.fit_plane(vertical)


def test_fit_plane_rejects_sparse_inliers():
    points = np.random.default_rng(4).uniform(-500.0, 500.0, (400, 3))
    with pytest.raises(ValueError, match=r"内点不足|朝向相机"):
        food_mask.fit_plane(points)


def test_segment_depth_validates_parameters_and_inputs():
    camera = dict(height=4, width=5, ppx=2, ppy=2, fx=10, fy=10, coeffs=[0] * 5, depth_scale_m=0.0001)
    raw = np.full((4, 5), 1000, np.uint16)
    with pytest.raises(ValueError, match="高度阈值"):
        food_mask.segment_depth(raw, camera, height_mm=0)
    with pytest.raises(ValueError, match="高度阈值"):
        food_mask.segment_depth(raw, camera, min_area_mm2=0)
    with pytest.raises(ValueError, match="uint16"):
        food_mask.segment_depth(raw.astype(np.uint8), camera)
    with pytest.raises(ValueError, match="uint16"):
        food_mask.segment_depth(raw, {**camera, "height": 5})
    with pytest.raises(ValueError, match="已校正"):
        food_mask.segment_depth(raw, {**camera, "coeffs": [0.1, 0, 0, 0, 0]})


def test_segment_depth_defaults_to_packaged_settings():
    config = food_mask.load_config()
    camera = config["streams"]["depth"]
    raw = np.full((camera["height"], camera["width"]), 4000, np.uint16)
    # A flat plane at 400 mm stays below the default 19 mm height threshold.
    labels, _ = food_mask.segment_depth(raw, camera)
    assert not labels.any()


def test_color_pixels_rejects_unknown_distortion_model():
    capture = dict(
        streams=dict(
            color=dict(
                width=10,
                height=10,
                fx=10,
                fy=10,
                ppx=5,
                ppy=5,
                coeffs=[0.1, 0, 0, 0, 0],
                model="distortion.brown_conrady",
            )
        ),
        depth_to_color=dict(rotation=np.eye(3).tolist(), translation_m=[0, 0, 0]),
    )
    with pytest.raises(ValueError, match="畸变模型"):
        food_mask.color_pixels(np.array([[0.0, 0.0, 200.0]]), capture)


def test_segment_food_validates_array_types():
    rgb = np.zeros((360, 640, 3), np.uint8)
    with pytest.raises(TypeError, match="NumPy"):
        food_mask.segment_food([[0]], rgb)  # type: ignore[arg-type]


def test_pair_and_run_errors(tmp_path):
    with pytest.raises(FileNotFoundError):
        food_mask.find_pair(tmp_path)
    with pytest.raises(ValueError, match="--depth"):
        food_mask.run(tmp_path, tmp_path / "out", depth="missing.png")
    with pytest.raises(FileNotFoundError, match="无法读取"):
        food_mask.run(tmp_path, tmp_path / "out", depth=tmp_path / "missing.png", rgb=tmp_path / "other.png")


def test_run_cli_main(tmp_path):
    sample = Path(__file__).parent / "D405"
    output = tmp_path / "result"
    food_mask.main([str(sample), "--output", str(output)])
    assert (output / "depth_labels.png").is_file()
