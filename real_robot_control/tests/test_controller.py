from dataclasses import replace
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

from pro630_control.controller import RoboFlow, Settings, execute_points, select_points
from viewpoint_planning import ViewpointPlanner, get_motion_points, load_config, matrix_to_euler_pose


class FakeClock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeElephantRobot:
    def __init__(self, *, stalled=False, ack="[ok]", lost_status=False, offset_mm=None):
        self.events = []
        self.coords = [0] * 6
        self.stalled = stalled
        self.ack = ack
        self.lost_status = lost_status
        self.started_move = False
        self.offset_mm = offset_mm

    def start_client(self):
        self.events.append("connect")
        return True

    def stop_client(self):
        self.events.append("disconnect")

    def invalid_coords(self):
        return [-1, -2, -3, -4, -1, -1]

    def get_coords(self):
        self.events.append("get_coords")
        return self.coords

    def send_command(self, command):
        operation, _, args = command.partition("(")
        self.events.append(operation)
        if operation == "state_check":
            return "1"
        if operation == "check_running":
            return "" if self.started_move and self.lost_status else "0"
        if operation == "set_coords":
            self.started_move = True
            if not self.stalled:
                self.coords = [float(value) for value in args.rstrip(")").split(",")[:6]]
                if self.offset_mm is not None:
                    self.coords[:3] = (np.asarray(self.coords[:3]) + self.offset_mm).tolist()
            return self.ack
        if operation == "wait_command_done":
            return "0"
        if operation == "task_stop":
            return "[ok]"
        raise AssertionError(command)


class ControllerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.points = get_motion_points()

    def setUp(self):
        clock = FakeClock()
        self.clock = clock
        patch_time = patch.multiple(
            "pro630_control.controller", monotonic=clock.monotonic, sleep=clock.sleep
        )
        patch_time.start()
        self.addCleanup(patch_time.stop)
        self.settings = Settings("test.local", 10, "ZYX", np.eye(4), np.eye(4), timeout_s=2)

    def test_executes_in_order_and_notifies_after_verified_feedback(self):
        # Give both frames a nonzero offset so forward and inverse mapping matter.
        base, tcp = np.eye(4), np.eye(4)
        base[:3, 3] = [.15, -.035, .055]
        tcp[:3, 3] = [.026, .002, .015]
        settings = replace(self.settings, T_base_B=base, T_F_tcp=tcp)
        client = FakeElephantRobot()
        points = select_points(self.points, [self.points[1].id, self.points[0].id])

        def capture(arrival):
            self.assertEqual(client.events[-2:], ["wait_command_done", "get_coords"])
            point = next(point for point in points if point.id == arrival.id)
            expected = matrix_to_euler_pose(
                settings.tcp_target(point), axes=settings.axes, length_unit="mm", angle_unit="deg"
            )
            np.testing.assert_allclose(client.coords, expected, atol=.001)
            np.testing.assert_allclose(arrival.T_BF_actual, point.candidate.T_BF_target, atol=2e-5)
            np.testing.assert_allclose(arrival.T_BC_actual, point.candidate.T_BC_target, atol=2e-5)
            client.events.append(f"capture:{arrival.id}")

        def factory(host, port):
            self.assertEqual((host, port), ("test.local", 5001))
            return client

        arrivals = execute_points(settings, points, on_capture=capture, client_factory=factory)
        self.assertEqual([arrival.id for arrival in arrivals], [point.id for point in points])
        self.assertEqual([event for event in client.events if event.startswith("capture:")],
                         [f"capture:{point.id}" for point in points])
        self.assertEqual(client.events[-1], "disconnect")
        self.assertGreaterEqual(self.clock.now, 2 * settings.settle_s)

    def test_timeout_stops_motion_and_skips_capture_and_later_waypoints(self):
        client = FakeElephantRobot(stalled=True)
        with self.assertRaises(TimeoutError):
            execute_points(self.settings, self.points[:2],
                           on_capture=lambda _: self.fail("Unexpected capture"),
                           client_factory=lambda *_: client)
        self.assertEqual(client.events.count("set_coords"), 1)
        self.assertEqual(client.events[-2:], ["task_stop", "disconnect"])

    def test_capture_failure_does_not_move_to_the_next_waypoint(self):
        client = FakeElephantRobot()

        def capture(_):
            self.assertEqual(client.events[-2:], ["wait_command_done", "get_coords"])
            raise RuntimeError("Camera disconnected")

        with self.assertRaisesRegex(RuntimeError, "Camera disconnected"):
            execute_points(self.settings, self.points[:2], on_capture=capture,
                           client_factory=lambda *_: client)
        self.assertEqual(client.events.count("set_coords"), 1)
        self.assertEqual(client.events[-1], "disconnect")

    def test_cancel_during_motion_sends_stop(self):
        client = FakeElephantRobot(stalled=True)
        client.get_angles = lambda: [0] * 6
        cancel = Event()
        driver = RoboFlow(client, self.settings)
        with self.assertRaises(InterruptedError):
            driver.move_and_wait(self.settings.tcp_target(self.points[0]),
                                 cancel=cancel, on_joints=lambda _: cancel.set())
        self.assertEqual(client.events.count("set_coords"), 1)
        self.assertEqual(client.events[-1], "task_stop")

    def test_settled_goal_calls_capture_even_if_actual_roi_exceeds_margin(self):
        point = self.points[0]
        target_camera = np.asarray(point.candidate.T_BC_target)
        cfg = load_config()
        height = cfg["camera"]["rgb"]["height"]
        bottom_limit = height - 1 - height * cfg["sampling"]["image_margin_fraction"][1]
        bottom_pixel = max(v for _, v in point.candidate.precheck.geometry["food_uv"])
        # Put the target half a pixel inside the bottom margin for any calibration.
        shift = bottom_limit - bottom_pixel - 0.5
        for stream in ("rgb", "depth"):
            cfg["camera"][stream]["cy"] += shift
        planner = ViewpointPlanner(cfg)
        self.assertTrue(planner.evaluate_pose(target_camera, point.height_index).accepted)

        client = FakeElephantRobot(offset_mm=-1.5 * target_camera[:3, 1])
        captures = []
        with patch("pro630_control.controller.load_config", return_value=cfg):
            arrivals = execute_points(self.settings, [point], on_capture=captures.append,
                                      client_factory=lambda *_: client)
        self.assertEqual(len(arrivals), 1)
        self.assertEqual(arrivals, captures)
        check = planner.evaluate_pose(arrivals[0].T_BC_actual, point.height_index)
        self.assertEqual(check.reason, "food_out_of_rgb_fov")

    def test_missing_status_and_rejected_command_attempt_to_stop(self):
        for client in (FakeElephantRobot(ack="invalid pose"), FakeElephantRobot(lost_status=True)):
            with self.subTest(client=client):
                with self.assertRaises(RuntimeError):
                    RoboFlow(client, self.settings).move_and_wait(
                        self.settings.tcp_target(self.points[0])
                    )
                self.assertEqual(client.events[-1], "task_stop")
                self.assertNotIn("wait_command_done", client.events)

    def test_invalid_readback_before_command_does_not_move(self):
        client = FakeElephantRobot()
        client.coords = client.invalid_coords()
        with self.assertRaisesRegex(RuntimeError, "Invalid Cartesian feedback"):
            RoboFlow(client, self.settings).move_and_wait(
                self.settings.tcp_target(self.points[0])
            )
        self.assertNotIn("set_coords", client.events)


if __name__ == "__main__":
    unittest.main()
