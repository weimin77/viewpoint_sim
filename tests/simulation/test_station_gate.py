import unittest
from unittest import mock

import numpy as np

from viewpoint.robot.robot_link import RobotLinkError, command_station


class FakeLink:
    def __init__(self, angles, *, moving=0, enabled=1):
        self.angles = np.asarray(angles, dtype=float)
        self.moving = moving
        self.enabled = enabled
        self.sent = []

    def exchange(self, name):
        if name == "state_check":
            return self.enabled
        if name == "check_running":
            return self.moving
        if name == "get_angles":
            return self.angles.tolist()
        if name == "get_coords":
            return [0.0] * 6
        raise AssertionError(name)

    def send(self, text):
        self.sent.append(text)
        return "set_angles:[ok]"


LIMITS = (np.full(6, -180.0), np.full(6, 180.0))


class StationGateTests(unittest.TestCase):
    def call(self, link, target, **kwargs):
        options = dict(
            speed=200,
            tolerance_deg=0.1,
            hold_s=0.0,
            timeout_s=0.5,
            poll_s=0.01,
            lower=LIMITS[0],
            upper=LIMITS[1],
            margin_deg=8.0,
        )
        options.update(kwargs)
        with mock.patch("viewpoint.robot.robot_link.sleep", return_value=None):
            return command_station(link, target, **options)

    def test_ack_requires_idle_and_matching_joints(self):
        link = FakeLink([0.0] * 6)
        ack = self.call(link, [0.0] * 6)
        self.assertEqual(ack["error_deg"], 0.0)
        self.assertEqual(ack["achieved_deg"], [0.0] * 6)
        self.assertIn("task_stop()\n", link.sent)
        self.assertTrue(any(text.startswith("set_angles(") for text in link.sent))

    def test_wrong_pose_times_out(self):
        link = FakeLink([10.0] * 6)
        with self.assertRaisesRegex(RobotLinkError, "not confirmed"):
            self.call(link, [0.0] * 6)

    def test_moving_robot_is_rejected_before_moving(self):
        link = FakeLink([0.0] * 6, moving=1)
        with self.assertRaisesRegex(RobotLinkError, "enabled and idle"):
            self.call(link, [0.0] * 6)
        self.assertEqual(link.sent, [])

    def test_disabled_robot_is_rejected_before_moving(self):
        link = FakeLink([0.0] * 6, enabled=0)
        with self.assertRaisesRegex(RobotLinkError, "enabled and idle"):
            self.call(link, [0.0] * 6)
        self.assertEqual(link.sent, [])

    def test_joint_margin_is_rejected(self):
        link = FakeLink([0.0] * 6)
        with self.assertRaisesRegex(RobotLinkError, "joint margin"):
            self.call(link, [175.0] * 6)
        self.assertEqual(link.sent, [])

    def test_invalid_target_and_speed_are_rejected(self):
        link = FakeLink([0.0] * 6)
        with self.assertRaises(RobotLinkError):
            self.call(link, [0.0] * 5)
        with self.assertRaises(RobotLinkError):
            self.call(link, [0.0] * 6, speed=50)


if __name__ == "__main__":
    unittest.main()
