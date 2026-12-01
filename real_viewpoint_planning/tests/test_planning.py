from dataclasses import asdict, replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from viewpoint_planning import ViewpointPlanner, get_motion_points, load_config, matrix_to_euler_pose
from viewpoint_planning.config import DEFAULT_CONFIG_PATH, validate_config


class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.config_path = DEFAULT_CONFIG_PATH
        self.cfg = load_config()
        self.planner = ViewpointPlanner(self.cfg)
        self.candidate = self.first_eligible(self.planner)

    @staticmethod
    def first_eligible(planner):
        return next(c for c in planner.iter_candidates(0) if c.precheck.accepted)

    def test_candidate_bounds_and_determinism(self):
        for layer in range(self.planner.height_count):
            candidates = list(self.planner.iter_candidates(layer))
            self.assertEqual(len(candidates), self.cfg["sampling"]["max_attempts_per_height"])
            self.assertEqual(candidates, list(self.planner.iter_candidates(layer)))
            self.assertTrue(any(c.precheck.accepted for c in candidates))
            for candidate in candidates:
                T = np.asarray(candidate.T_BC_target)
                expected = self.cfg["roi"]["tray_z_B_m"] + candidate.base_height_above_tray_m
                self.assertAlmostEqual(T[2, 3], expected + candidate.z_jitter_m)

    def test_minimal_config_derives_defaults_and_accepts_overrides(self):
        minimal = json.loads(self.config_path.read_text())
        minimal["sampling"].pop("target_per_height", None)
        minimal["sampling"].pop("max_attempts_per_height", None)
        self.assertEqual(self.cfg["units"], "m_rad")
        self.assertEqual(self.cfg["roi"]["tray_z_B_m"], .095)
        self.assertEqual(self.cfg["camera"]["depth"], self.cfg["camera"]["rgb"])
        self.assertEqual(self.cfg["camera"]["T_CD"], np.eye(4).tolist())
        defaults = validate_config(minimal)["sampling"]
        self.assertEqual(defaults["target_per_height"], 4)
        self.assertEqual(defaults["max_attempts_per_height"], 180)
        self.assertEqual(self.cfg["sampling"]["tray_min_ratio_by_height"], [0, 0, 0])
        self.assertEqual(self.candidate, self.first_eligible(ViewpointPlanner(minimal)))
        self.assertEqual(validate_config(minimal),
                         validate_config({**minimal, "units": "mm_rad"}))

        minimal["sampling"]["heights_above_tray"] = [261]
        minimal["sampling"]["max_attempts_per_height"] = 2
        minimal["roi"]["tray_corners_B"][0][2] += 2
        with self.assertRaisesRegex(ValueError, "tray_z_B"):
            ViewpointPlanner(minimal)
        minimal["roi"]["tray_z_B"] = 95
        tuned = ViewpointPlanner(minimal)
        self.assertEqual(len(list(tuned.iter_candidates(0))), 2)

    def test_flange_feedback_round_trip_and_json_contract(self):
        arrival = self.planner.evaluate_arrival(
            self.candidate, T_BF_actual=self.candidate.T_BF_target
        )
        self.assertTrue(arrival.check.accepted)
        np.testing.assert_allclose(arrival.T_BC_actual, self.candidate.T_BC_target, atol=1e-12)
        self.assertAlmostEqual(arrival.position_error_m, 0)
        self.assertAlmostEqual(arrival.rotation_error_deg, 0)
        self.assertAlmostEqual(arrival.height_above_tray_m,
                               self.candidate.base_height_above_tray_m)
        json.dumps(asdict(arrival), allow_nan=False)

    def test_motion_pose_euler_axes_and_units(self):
        transform = np.eye(4)
        transform[:3, 3] = [.12, -.08, .3]
        for axes in ("xyz", "ZYX"):
            with self.subTest(axes=axes):
                expected = dict(x=10, y=20, z=30)
                transform[:3, :3] = Rotation.from_euler(
                    axes, [expected[axis] for axis in axes.lower()], degrees=True
                ).as_matrix()
                pose = matrix_to_euler_pose(
                    transform, axes=axes, length_unit="mm", angle_unit="deg"
                )
                np.testing.assert_allclose(pose, [120, -80, 300, 10, 20, 30])
                pose = matrix_to_euler_pose(
                    transform, axes=axes, length_unit="m", angle_unit="rad"
                )
                np.testing.assert_allclose(pose[:3], [.12, -.08, .3])
                np.testing.assert_allclose(pose[3:], np.deg2rad([10, 20, 30]))

    def test_get_motion_points_returns_filtered_targets_by_layer(self):
        points = get_motion_points()
        self.assertEqual([point.height_index for point in points], [0] * 8 + [1] * 8 + [2] * 8)
        self.assertEqual(len({point.id for point in points}), len(points))
        for point in points:
            self.assertTrue(point.candidate.precheck.accepted)
            np.testing.assert_allclose(
                point.pose[:3], np.asarray(point.candidate.T_BF_target)[:3, 3] * 1000
            )
        first = points[0].candidate
        self.assertTrue(self.planner.evaluate_arrival(first, T_BF_actual=first.T_BF_target)
                        .check.accepted)

        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.json"
            cfg = json.loads(self.config_path.read_text())
            cfg["sampling"].update(min_axis_angle_deg=180, deduplicate_across_heights=True)
            options = dict(axes="ZYX", length_unit="m", angle_unit="rad")
            cfg["motion_output"] = options
            path.write_text(json.dumps(cfg))
            with patch("viewpoint_planning.config.DEFAULT_CONFIG_PATH", path):
                selected, = get_motion_points()
            self.assertEqual(selected.candidate, first)
            self.assertEqual(selected.pose, matrix_to_euler_pose(first.T_BF_target, **options))

    def test_millimeter_mount_matches_meter_mount(self):
        mount_mm = json.loads(self.config_path.read_text())["camera"]["T_FC"]
        self.cfg["camera"]["T_FC_mm"] = mount_mm
        with self.assertRaisesRegex(ValueError, "Specify only one"):
            ViewpointPlanner(self.cfg)
        del self.cfg["camera"]["T_FC"]
        self.assertEqual(self.candidate, self.first_eligible(ViewpointPlanner(self.cfg)))

    def test_measured_pose_geometry_tolerance_and_diversity(self):
        config = json.loads(self.config_path.read_text())
        config["arrival"] = {"max_position_error": 2}
        planner = ViewpointPlanner(config)
        first = planner.evaluate_arrival(self.candidate, T_BC_actual=self.candidate.T_BC_target)
        another = replace(self.candidate, id="another-candidate")
        duplicate = planner.evaluate_arrival(
            another, T_BC_actual=self.candidate.T_BC_target, accepted_views=[first]
        )
        self.assertEqual(duplicate.check.reason, "duplicate_axis")
        moved = np.array(self.candidate.T_BC_target)
        moved[0, 3] += .003
        self.assertTrue(planner.evaluate_pose(moved, 0).accepted)
        missed = planner.evaluate_arrival(another, T_BC_actual=moved)
        self.assertEqual(missed.check.reason, "arrived_pose_out_of_tolerance")
        moved[0, 3] += 1
        missed = planner.evaluate_arrival(another, T_BC_actual=moved)
        self.assertEqual(missed.check.reason, "food_out_of_rgb_fov")

    def test_depth_projection_uses_own_resolution_and_extrinsic(self):
        candidate = next(c for c in self.planner.iter_candidates(1) if c.precheck.accepted)
        transform = self.cfg["camera"].pop("T_CD")
        self.cfg["camera"]["T_CD_mm"] = transform
        depth = self.cfg["camera"]["depth"]
        for key in ("width", "height", "fx", "fy", "cx", "cy"):
            depth[key] /= 2
        transform[0][3] = 5
        planner = ViewpointPlanner(self.cfg)
        result = planner.evaluate_pose(candidate.T_BC_target, 1)
        self.assertTrue(result.accepted)
        margin_x, margin_y = self.cfg["sampling"]["image_margin_fraction"]
        np.testing.assert_allclose(result.geometry["depth_margin_px"],
                                   [depth["width"] * margin_x, depth["height"] * margin_y])
        transform[0][3] = 500
        result = ViewpointPlanner(self.cfg).evaluate_pose(candidate.T_BC_target, 1)
        self.assertEqual(result.reason, "food_out_of_depth_fov")

    def test_rejects_nonrigid_feedback_and_unrectified_intrinsics(self):
        invalid = np.array(self.candidate.T_BC_target)
        invalid[:3, 0] *= 2
        with self.assertRaisesRegex(ValueError, "rigid transform"):
            self.planner.evaluate_arrival(self.candidate, T_BC_actual=invalid)
        self.cfg["camera"]["rgb"]["coeffs"] = [.01, 0, 0, 0, 0]
        with self.assertRaisesRegex(ValueError, "rectified stream"):
            ViewpointPlanner(self.cfg)


if __name__ == "__main__":
    unittest.main()
