import importlib.util
from pathlib import Path
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "record_robot_poses.py"
spec = importlib.util.spec_from_file_location("record_robot_poses", SCRIPT)
recorder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recorder)


class PoseDistanceTests(unittest.TestCase):
    def test_first_pose_is_always_recorded(self):
        self.assertTrue(recorder._pose_distance(None, {"joints_deg": [0] * 6,
                                                       "tcp_pose": [0] * 6}, 5.0, 20.0))

    def test_small_motion_is_not_a_new_pose(self):
        last = {"joints_deg": [0, 0, 0, 0, 0, 0], "tcp_pose_mm_deg": [400, 60, 415, 180, 0, 90]}
        sample = {"joints_deg": [1, 0, 0, 0, 0, 0], "tcp_pose": [405, 60, 415, 180, 0, 90]}
        self.assertFalse(recorder._pose_distance(last, sample, 5.0, 20.0))

    def test_joint_or_tcp_travel_counts_as_a_new_pose(self):
        last = {"joints_deg": [0, 0, 0, 0, 0, 0], "tcp_pose_mm_deg": [400, 60, 415, 180, 0, 90]}
        joint_moved = {"joints_deg": [8, 0, 0, 0, 0, 0], "tcp_pose": [400, 60, 415, 180, 0, 90]}
        tcp_moved = {"joints_deg": [0, 0, 0, 0, 0, 0], "tcp_pose": [400, 60, 440, 180, 0, 90]}
        self.assertTrue(recorder._pose_distance(last, joint_moved, 5.0, 20.0))
        self.assertTrue(recorder._pose_distance(last, tcp_moved, 5.0, 20.0))


if __name__ == "__main__":
    unittest.main()
