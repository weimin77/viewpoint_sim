"""ROI clipping and boundary-preserving refinement for the D405 segmentation."""

import json

import numpy as np
import pytest

from viewpoint.perception import food_mask


def _plane_scene():
    camera = dict(height=120, width=160, ppx=80, ppy=60, fx=150, fy=150, coeffs=[0] * 5, depth_scale_m=0.0001)
    raw = np.full((120, 160), 4000, np.uint16)
    raw[20:50, 20:70] = 3500
    raw[70:110, 100:150] = 3500
    return raw, camera


def test_roi_clips_instances_and_rejects_invalid_rectangles():
    raw, camera = _plane_scene()
    settings = {"depth_range_mm": [100, 800], "height_mm": 10, "min_area_mm2": 100}
    labels, _ = food_mask.segment_depth(raw, camera, settings=settings)
    assert labels.max() == 2
    clipped, _ = food_mask.segment_depth(raw, camera, settings=settings, roi_xyxy=[0, 0, 80, 120])
    assert clipped.max() == 1
    assert clipped[30, 30] == 1 and clipped[90, 120] == 0
    for bad in ([10, 10, 5, 20], [0, 0, 160, 121], [1.5, 0, 10, 10], [0, 0, 10]):
        with pytest.raises(ValueError, match="ROI"):
            food_mask.segment_depth(raw, camera, settings=settings, roi_xyxy=bad)


def test_load_config_validates_roi_entry(tmp_path):
    config = food_mask.load_config()
    config["segmentation"]["roi_xyxy"] = [0, 0, 10]
    path = tmp_path / "config.json"
    path.write_text(json.dumps(config), encoding="utf-8")
    with pytest.raises(ValueError, match="roi_xyxy"):
        food_mask.load_config(path)


def test_refine_keeps_depth_silhouette_and_adds_nearby_boundary():
    projected = np.zeros((80, 80), np.uint16)
    projected[30:50, 30:50] = 1
    bgr = np.zeros((80, 80, 3), np.uint8)
    bgr[:] = (40, 40, 40)
    bgr[30:50, 30:50] = (180, 90, 30)
    bgr[50:56, 30:50] = (170, 85, 25)
    refined = food_mask.refine(bgr, projected, band_px=8)
    assert np.all(refined[30:50, 30:50] == 1)
    assert int((refined > 0).sum()) >= int((projected > 0).sum())
    assert refined[10, 40] == 0 and refined[70, 40] == 0
    with pytest.raises(ValueError, match="band_px"):
        food_mask.refine(bgr, projected, band_px=-1)


def test_hysteresis_grows_only_near_strong_region():
    camera = dict(height=100, width=120, ppx=60, ppy=50, fx=200, fy=200, coeffs=[0] * 5, depth_scale_m=0.0001)
    raw = np.full((100, 120), 4000, np.uint16)
    raw[30:50, 30:50] = 3600
    raw[50:60, 30:50] = 3850
    raw[80:95, 80:100] = 3950
    settings = {
        "depth_range_mm": [100, 800],
        "height_mm": 10,
        "height_low_mm": 5,
        "min_area_mm2": 50,
        "grow_max_px": 6,
    }
    labels, _ = food_mask.segment_depth(raw, camera, settings=settings)
    assert labels.max() == 1
    assert labels[55, 40] == 1
    assert labels[85, 90] == 0


def test_frame_strip_filter_preserves_compact_and_interior_objects():
    camera = dict(height=180, width=280, ppx=140, ppy=90, fx=250, fy=250, depth_scale_m=0.0001)
    raw = np.full((180, 280), 4000, np.uint16)
    raw[30:160, :18] = 3600
    raw[45:85, -40:] = 3600
    raw[110:128, 80:210] = 3600
    labels, _ = food_mask.segment_depth(raw, camera, min_area_mm2=100)
    assert labels.max() == 2
    assert not labels[:, :18].any()
    assert labels[60, -1] and labels[120, 150]


def test_refine_extends_connected_end_within_limit():
    projected = np.zeros((160, 300), np.uint16)
    projected[60:100, 100:220] = 1
    bgr = np.full((160, 300, 3), 35, np.uint8)
    bgr[60:100, 60:220] = (100, 130, 150)
    bgr[60:100, 235:255] = (100, 130, 150)
    narrow = food_mask.refine(bgr, projected, band_px=20)
    extended = food_mask.refine(bgr, projected, band_px=60)
    assert narrow[80, 65] == 0
    assert extended[80, 65] == 1
    assert extended[80, 245] == 0
    assert np.all(extended[projected > 0] == 1)
    np.testing.assert_array_equal(food_mask.refine(bgr, projected, band_px=0), projected)
