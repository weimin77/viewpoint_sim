import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from viewpoint.calibration.mapping import (
    fit_robot_frame,
    kabsch,
    pose_errors,
    search_joint_signs,
    summarize,
    tcp_matrix,
)
from viewpoint.simulation.config import ROOT, load_config
from viewpoint.simulation.kinematics import Kinematics

SIGNS = np.array([1.0, -1.0, 1.0, 1.0, -1.0, 1.0])


def synthetic_case(seed=3, noise_mm=0.0, noise_deg=0.0):
    cfg = load_config()
    kin = Kinematics(ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"], cfg["robot"]["base_position_B_m"])
    rng = np.random.default_rng(seed)
    base = np.eye(4)
    base[:3, :3] = Rotation.from_euler("z", 35, degrees=True).as_matrix()
    base[:3, 3] = [0.32, -0.18, 0.02]
    tool = np.eye(4)
    tool[:3, :3] = Rotation.from_euler("x", 4, degrees=True).as_matrix()
    tool[:3, 3] = [0.0, 0.0, 0.018]
    joints = [rng.uniform(kin.lower * 0.6, kin.upper * 0.6) for _ in range(6)]
    joints = np.degrees(np.array(joints)) * SIGNS
    poses = []
    for row in joints:
        model = kin.fk(np.radians(SIGNS * row))
        actual = base @ model @ tool
        if noise_mm or noise_deg:
            actual = actual.copy()
            actual[:3, 3] += rng.normal(scale=noise_mm / 1000.0, size=3)
            actual[:3, :3] = (
                Rotation.from_rotvec(rng.normal(scale=np.radians(noise_deg), size=3)).as_matrix() @ actual[:3, :3]
            )
        poses.append(actual)
    return kin, joints, poses, base, tool


class MappingFitTests(unittest.TestCase):
    def test_kabsch_recovers_a_known_transform(self):
        rng = np.random.default_rng(0)
        points = rng.normal(size=(6, 3))
        rotation = Rotation.from_euler("zyx", [20, -10, 5], degrees=True).as_matrix()
        target = points @ rotation.T + [0.1, 0.2, 0.3]
        fitted_rotation, fitted_translation = kabsch(points, target)
        np.testing.assert_allclose(fitted_rotation, rotation, atol=1e-12)
        np.testing.assert_allclose(fitted_translation, [0.1, 0.2, 0.3], atol=1e-12)

    def test_pose_error_is_zero_for_identical_poses(self):
        pose = tcp_matrix([100, 200, 300, 10, 20, 30])
        self.assertEqual(pose_errors(pose, pose), (0.0, 0.0))

    def test_sign_search_recovers_the_generating_signs(self):
        kin, joints, poses, _, _ = synthetic_case()
        results = search_joint_signs(kin, joints, poses)
        best = results[0]
        self.assertEqual(best["signs"], SIGNS.astype(int).tolist())
        # LM stops at ~1e-8 relative precision on this conditioning; arccos near
        # one costs a few microdegrees, so compare against a sub-arcsecond bound.
        self.assertLess(best["position_rms_mm"], 1e-3)
        self.assertLess(best["rotation_rms_deg"], 1e-4)
        self.assertGreater(results[-1]["score"], 1.0)
        self.assertIn("signs", summarize(results, top=2)[0])

    def test_fit_recovers_base_and_tool_transforms(self):
        kin, joints, poses, base, tool = synthetic_case(seed=11)
        result = fit_robot_frame(kin, joints, poses, SIGNS)
        np.testing.assert_allclose(np.array(result["T_ctrl_model_base"]), base, atol=1e-7)
        np.testing.assert_allclose(np.array(result["T_flange_tcp"]), tool, atol=1e-7)
        self.assertEqual(len(result["per_pose"]), 6)

    def test_noise_keeps_the_right_signs_on_top(self):
        kin, joints, poses, _, _ = synthetic_case(seed=5, noise_mm=0.2, noise_deg=0.02)
        results = search_joint_signs(kin, joints, poses)
        self.assertEqual(results[0]["signs"], SIGNS.astype(int).tolist())
        self.assertLess(results[0]["position_rms_mm"], 0.5)
        self.assertLess(results[0]["rotation_rms_deg"], 0.1)

    def test_rejects_mismatched_shapes(self):
        kin, joints, poses, _, _ = synthetic_case(seed=1)
        with self.assertRaises(ValueError):
            fit_robot_frame(kin, joints[:3], poses, SIGNS)
        with self.assertRaises(ValueError):
            fit_robot_frame(kin, joints, poses, SIGNS[:5])


if __name__ == "__main__":
    unittest.main()
