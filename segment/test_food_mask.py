import json
import shutil
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from segment.food_mask import color_pixels, find_pair, load_config, project_labels, run, segment_depth, segment_food


class FoodMaskTests(unittest.TestCase):
    def test_tilted_plane_and_invalid_pixels(self):
        camera = dict(height=120, width=200, ppx=100, ppy=60, fx=150, fy=150,
                      coeffs=[0]*5, depth_scale_m=0.0001)
        y, x = np.indices((120, 200))
        raw = np.rint(4000 / (1 + 0.001*x + 0.0003*y)).astype(np.uint16)
        raw[40:80, 60:110] -= 350
        raw[:10] = 0
        raw[50:60, 70:80] = 65535
        ids, _ = segment_depth(raw, camera, min_area_mm2=300)
        self.assertEqual(ids.max(), 1)
        self.assertEqual(ids[60, 90], 1)
        self.assertEqual(ids[55, 75], 0)
        self.assertFalse(ids[:40].any())

    def test_projected_area_at_different_depths(self):
        camera = dict(height=160, width=240, ppx=120, ppy=80, fx=300, fy=300,
                      depth_scale_m=0.0001)
        raw = np.full((160, 240), 7000, np.uint16)
        # Two 60 mm squares and one 30 mm square. The last two have equal pixel counts.
        raw[50:110, 20:80] = 3000
        raw[50:80, 110:140] = 6000
        raw[50:80, 180:210] = 3000
        ids, _ = segment_depth(raw, camera, min_area_mm2=1600)
        self.assertEqual(ids.max(), 2)
        self.assertGreater(ids[65, 50], 0)
        self.assertGreater(ids[65, 125], 0)
        self.assertEqual(ids[65, 195], 0)

    def test_column_order_translation_and_occlusion(self):
        capture = dict(streams=dict(color=dict(width=10, height=10, fx=10, fy=10,
                                               ppx=5, ppy=5, coeffs=[0]*5)),
                       depth_to_color=dict(rotation=[[0, 1, 0], [-1, 0, 0], [0, 0, 1]],
                                           translation_m=[0.01, 0, 0]))
        xyz = np.array([[20, 10, 200], [40, 10, 400], [0, 0, -1]])
        x, y, _ = color_pixels(xyz, capture)
        np.testing.assert_allclose([x[:2], y[:2]], [[5, 5], [6, 6]])
        result = project_labels(np.array([[1, 2, 3]]), xyz[None], capture)
        self.assertEqual(result[6, 5], 1)
        self.assertEqual(np.count_nonzero(result), 1)

    def test_pair_selection(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            for name in ("depth_z16.png", "depth_aligned_z16.png", "rgb.png"):
                (folder / name).touch()
            self.assertEqual(find_pair(folder), (folder / "depth_z16.png", folder / "rgb.png"))
            (folder / "depth_01.png").touch()
            (folder / "rgb_02.png").touch()
            self.assertEqual(find_pair(folder)[0].name, "depth_z16.png")
            (folder / "rgb_01.png").touch()
            with self.assertRaisesRegex(ValueError, "多组"):
                find_pair(folder)

    def test_explicit_files_and_config(self):
        sample = Path(__file__).parent / "D405"
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            config = load_config()
            config["segmentation"]["min_area_mm2"] = 999999
            path = folder / "custom.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            output = folder / "result"
            run(folder, output, config=path, depth=next(sample.glob("depth_*.png")),
                rgb=next(sample.glob("rgb_*.png")))
            self.assertFalse(cv2.imread(str(output / "depth_mask.png"), -1).any())

    def test_array_validation(self):
        depth = np.zeros((360, 640), np.uint16)
        rgb = np.zeros((360, 640, 3), np.uint8)
        with self.assertRaisesRegex(ValueError, "uint16"):
            segment_food(depth.astype(np.uint8), rgb)
        with self.assertRaisesRegex(ValueError, "三通道"):
            segment_food(depth, rgb[..., 0])
        with self.assertRaisesRegex(ValueError, "color_order"):
            segment_food(depth, rgb, color_order="XYZ")

    def test_images_only(self):
        folder = Path(__file__).parent / "D405"
        with tempfile.TemporaryDirectory() as temp:
            images = Path(temp) / "images"
            images.mkdir()
            for name in ("depth", "rgb"):
                shutil.copyfile(next(folder.glob(name + "_*.png")), images / (name + ".png"))
            output = Path(temp) / "result"
            depth = cv2.imread(str(images / "depth.png"), cv2.IMREAD_UNCHANGED)
            rgb = cv2.cvtColor(cv2.imread(str(images / "rgb.png")), cv2.COLOR_BGR2RGB)
            result = segment_food(depth, rgb)
            run(images, output)
            for name in ("depth", "rgb", "refined"):
                ids = cv2.imread(str(output / f"{name}_labels.png"), -1)
                mask = cv2.imread(str(output / f"{name}_mask.png"), -1)
                np.testing.assert_array_equal(ids, getattr(result, name + "_labels"))
                np.testing.assert_array_equal(mask, getattr(result, name + "_mask"))
                self.assertEqual(mask.shape, (360, 640))
                np.testing.assert_array_equal(np.unique(ids), [0, 1, 2, 3])
                np.testing.assert_array_equal(mask, (ids > 0) * 255)
                self.assertEqual(len(set(ids[[100, 175, 235], [400, 375, 290]]) - {0}), 3)
