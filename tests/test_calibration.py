import json
import math
import unittest

import numpy as np

from viewpoint_sim.calibration import (
    CalibrationError,
    compose_camera_mount,
    declared_base_frame,
    euler_zyx_matrix,
    frame_report,
    normalize_transform,
    project_transform,
    rigid_metrics,
)
from viewpoint_sim.config import ROOT, load_config, mount_transform, validate_config

# Archived 640x360 result H = T_TCP<-camera (mm). Its rotation is orthonormal to
# about 1e-6, so it passes the shared 1e-6 rigid test without being exact.
H_640 = [
    [0.412746, -0.910845, -0.001711, -1.894342],
    [0.910637, 0.412610, 0.022216, -10.513329],
    [-0.019530, -0.010727, 0.999752, 22.636575],
    [0.0, 0.0, 0.0, 1.0],
]
# Archived 848x480 result; det 0.99909, so it fails the strict rigid check.
H_848 = [
    [0.411817, -0.911264, -0.002044, -2.429869],
    [0.910098, 0.411697, 0.020139, -11.849154],
    [-0.017511, -0.010156, 0.999795, 20.715744],
    [0.0, 0.0, 0.0, 1.0],
]
IDENTITY_MM = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0],
               [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def translated(x, y, z):
    matrix = np.array(IDENTITY_MM, dtype=float)
    matrix[:3, 3] = [x, y, z]
    return matrix.tolist()


class RigidMetricsTests(unittest.TestCase):
    def test_identity_is_rigid(self):
        metrics = rigid_metrics(np.eye(4))
        self.assertTrue(metrics["rigid"])
        self.assertAlmostEqual(metrics["determinant"], 1.0)

    def test_archived_matrices_are_classified(self):
        self.assertTrue(rigid_metrics(H_640)["rigid"])
        self.assertLess(rigid_metrics(H_640)["orthonormality_error"], 1e-5)
        eight = rigid_metrics(H_848)
        self.assertFalse(eight["rigid"])
        self.assertGreater(eight["orthonormality_error"], 1e-3)
        self.assertLess(eight["determinant"], 1.0)

    def test_bottom_row_and_shape_are_rejected(self):
        bad = np.eye(4)
        bad[3, 0] = 0.01
        self.assertFalse(rigid_metrics(bad)["rigid"])
        with self.assertRaises(CalibrationError):
            rigid_metrics([[1, 0], [0, 1]])
        with self.assertRaises(CalibrationError):
            rigid_metrics([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, np.nan]])

    def test_projection_returns_a_proper_rotation(self):
        projected, correction = project_transform(H_848)
        self.assertGreater(correction, 1e-4)
        metrics = rigid_metrics(projected)
        self.assertTrue(metrics["rigid"])
        self.assertAlmostEqual(metrics["determinant"], 1.0)
        np.testing.assert_allclose(projected[:3, 3], np.array(H_848)[:3, 3])


class NormalizeTransformTests(unittest.TestCase):
    def test_report_policy_keeps_the_archived_matrix(self):
        value = normalize_transform(H_848, "H", unit="mm", policy="report")
        self.assertFalse(value.projected)
        self.assertEqual(value.correction, 0.0)
        self.assertFalse(value.metrics["rigid"])
        np.testing.assert_allclose(value.matrix_m[:3, :3], np.array(H_848)[:3, :3])
        np.testing.assert_allclose(value.matrix_m[:3, 3], np.array(H_848)[:3, 3] / 1000)

    def test_project_policy_makes_the_matrix_exact(self):
        value = normalize_transform(H_640, "H", unit="mm", policy="project")
        self.assertTrue(value.projected)
        self.assertGreater(value.correction, 0.0)
        self.assertTrue(value.metrics["rigid"])
        self.assertGreater(value.input_metrics["orthonormality_error"], 0.0)
        self.assertTrue(np.allclose(value.matrix_m[:3, :3].T @ value.matrix_m[:3, :3],
                                    np.eye(3), atol=1e-15, rtol=0))

    def test_reject_policy_fails_loudly(self):
        with self.assertRaisesRegex(CalibrationError, "not a proper rigid transform"):
            normalize_transform(H_848, "H", unit="mm", policy="reject")

    def test_invalid_policy_and_unit_are_rejected(self):
        with self.assertRaises(CalibrationError):
            normalize_transform(H_640, "H", policy="guess")
        with self.assertRaises(CalibrationError):
            normalize_transform(H_640, "H", unit="cm")


class ComposeTests(unittest.TestCase):
    def test_tool_offset_is_applied_before_the_camera(self):
        camera = {"hand_eye": {"T_tcp_camera_mm": translated(1, 2, 3)}}
        robot = {"tool": {"T_flange_tcp_mm": translated(10, 20, 30)}}
        mount, report = compose_camera_mount(camera, robot)
        np.testing.assert_allclose(mount[:3, 3], [0.011, 0.022, 0.033], atol=1e-12)
        self.assertEqual(report["source"], "hand_eye")
        self.assertTrue(report["composed_metrics"]["rigid"])

    def test_missing_tool_defaults_to_identity(self):
        camera = {"hand_eye": {"T_tcp_camera_mm": translated(1, 2, 3)}}
        mount, _ = compose_camera_mount(camera, {})
        np.testing.assert_allclose(mount[:3, 3], [0.001, 0.002, 0.003], atol=1e-12)

    def test_verified_flags_must_be_boolean(self):
        camera = {"hand_eye": {"T_tcp_camera_mm": translated(0, 0, 0), "verified": "yes"}}
        with self.assertRaisesRegex(CalibrationError, "verified"):
            compose_camera_mount(camera, {})

    def test_declared_base_frame_is_validated(self):
        self.assertIsNone(declared_base_frame({}))
        block = declared_base_frame({"base": {"T_model_base_controller_base_mm": translated(1, 2, 3),
                                              "verified": False}})
        self.assertFalse(block["applied"])
        self.assertFalse(block["verified"])
        with self.assertRaises(CalibrationError):
            declared_base_frame({"base": {"T_model_base_controller_base_mm": [[1, 0, 0, 0]] * 4}})


class EulerTests(unittest.TestCase):
    def test_rotation_convention_is_rz_ry_rx(self):
        matrix = euler_zyx_matrix([0, 0, 0, 0, 0, 90])
        np.testing.assert_allclose(matrix[:3, :3],
                                   [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
        moved = euler_zyx_matrix([1, 2, 3, 0, 0, 90]) @ np.array([1, 0, 0, 1])
        np.testing.assert_allclose(moved[:3], [1, 3, 3], atol=1e-12)


class DefaultConfigTests(unittest.TestCase):
    def test_default_config_binds_the_measured_flange_camera(self):
        cfg = load_config()
        camera = cfg["camera"]
        self.assertEqual(camera["mount_source"], "T_FC")
        self.assertEqual(camera["rgb"]["width"], 640)
        self.assertEqual(camera["rgb"]["height"], 360)
        self.assertAlmostEqual(camera["rgb"]["fx"], 327.52133178710938)
        self.assertAlmostEqual(camera["rgb"]["cy"], 183.80570983886719)
        mount = mount_transform(cfg)
        # 2026-12-04 calibrateHandEye result: optical centre 37.1 mm out along
        # the tool axis, camera axis is link6 +X.
        np.testing.assert_allclose(mount[:3, 3] * 1000, [37.125902, 5.352761, 5.988325], atol=1e-6)
        np.testing.assert_allclose(np.abs(mount[:3, 2]), [1.0, 0.0, 0.0], atol=0.02)
        self.assertTrue(rigid_metrics(mount)["rigid"])

    def test_default_joint_mapping_is_verified(self):
        cfg = load_config()
        mapping = cfg["robot"]["joint_mapping"]
        self.assertTrue(mapping["verified"])
        self.assertEqual(mapping["signs"], [1, 1, 1, 1, 1, -1])
        self.assertEqual(mapping["offsets_deg"], [0.0, 90.0, 0.0, 90.0, 0.0, 0.0])
        from viewpoint_sim.config import apply_joint_mapping
        np.testing.assert_allclose(apply_joint_mapping(cfg, [-4.0, -94.6, 99.7, -102.1, -91.3, -0.4]),
                                   [-4.0, -4.6, 99.7, -12.1, -91.3, 0.4], atol=1e-9)

    def test_bad_joint_mapping_is_rejected(self):
        raw = json.loads((ROOT / "configs/default.json").read_text(encoding="utf-8"))
        raw["robot"]["joint_mapping"]["signs"] = [1, 1, 0, 1, 1, 1]
        with self.assertRaisesRegex(ValueError, "joint_mapping"):
            validate_config(raw)
        raw = json.loads((ROOT / "configs/default.json").read_text(encoding="utf-8"))
        raw["robot"]["joint_mapping"]["verified"] = "yes"
        with self.assertRaisesRegex(ValueError, "joint_mapping"):
            validate_config(raw)

    def test_expanded_config_is_json_round_trippable(self):
        cfg = load_config()
        restored = validate_config(json.loads(json.dumps(cfg)))
        np.testing.assert_allclose(mount_transform(restored), mount_transform(cfg))

    def test_legacy_translation_mount_still_loads(self):
        raw = json.loads((ROOT / "configs/default.json").read_text(encoding="utf-8"))
        raw["camera"].pop("T_FC")
        raw["camera"]["mount"] = {"translation_F_m": [0.075, 0, 0],
                                  "rpy_FC_rad": [0, math.pi / 2, 0]}
        cfg = validate_config(raw)
        self.assertEqual(cfg["camera"]["mount_source"], "mount")
        mount = mount_transform(cfg)
        np.testing.assert_allclose(mount[:3, 3], [0.075, 0, 0], atol=1e-12)
        np.testing.assert_allclose(mount[:3, 2], [1, 0, 0], atol=1e-12)

    def test_non_rigid_T_FC_is_rejected(self):
        raw = json.loads((ROOT / "configs/default.json").read_text(encoding="utf-8"))
        raw["camera"]["T_FC"] = H_848
        with self.assertRaisesRegex(CalibrationError, "camera.T_FC"):
            validate_config(raw)

    def test_frames_report_uses_the_calibrated_chain(self):
        report = frame_report()
        cfg = load_config()
        from viewpoint_sim.kinematics import Kinematics
        kin = Kinematics(ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                         cfg["robot"]["base_position_B_m"])
        expected = kin.fk(np.array(cfg["robot"]["home_q_rad"])) @ mount_transform(cfg)
        np.testing.assert_allclose(np.array(report["pose"]["T_BC_m"]), expected, atol=1e-12)
        self.assertEqual(report["intrinsics"]["width"], 640)
        self.assertEqual(report["camera_mount_source"], "T_FC")


if __name__ == "__main__":
    unittest.main()
