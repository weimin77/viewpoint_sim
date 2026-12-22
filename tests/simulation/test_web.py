import json
import secrets
import threading
import unittest
from http.server import ThreadingHTTPServer
from time import monotonic
from unittest import mock
from urllib.error import HTTPError
from urllib.request import Request
from urllib.request import urlopen as open_url

import mujoco
import numpy as np

from viewpoint.gui.web.app import Handler
from viewpoint.robot.telemetry import LiveTwin, RoboFlowTelemetry, retry_delay
from viewpoint.service.simulation import Simulation
from viewpoint.simulation.config import load_config
from viewpoint.simulation.web_scene import set_camera_preset, update_scene
from viewpoint.simulation.world import World


class FakeSimulation:
    def __init__(self):
        self.started = []

    def start(self, action, real=False):
        self.started.append((action, real))

    def snapshot(self):
        return {"busy": False, "status": "Ready"}

    def image(self, name):
        return b"jpeg" if name == "scene" else None


class WebHandlerTests(unittest.TestCase):
    def setUp(self):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.token = secrets.token_urlsafe()
        self.server.simulation = FakeSimulation()
        self.thread = threading.Thread(target=self.server.serve_forever)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"

    def open_local(self, request):
        url = request.full_url if isinstance(request, Request) else request
        self.assertTrue(url.startswith(self.url + "/"))
        return open_url(request, timeout=5)  # noqa: S310 - restricted to the test loopback server

    def tearDown(self):
        self.server.shutdown()
        self.thread.join()
        self.server.server_close()

    def test_state_image_and_missing_preview(self):
        with self.open_local(self.url + "/api/state") as response:
            self.assertEqual(json.load(response)["status"], "Ready")
        with self.open_local(self.url + "/api/scene.jpg") as response:
            self.assertEqual(response.read(), b"jpeg")
            self.assertEqual(response.headers.get_content_type(), "image/jpeg")
        with self.assertRaises(HTTPError) as error:
            self.open_local(self.url + "/api/camera.jpg")
        self.assertEqual(error.exception.code, 404)

    def capture_request(self, payload):
        return Request(self.url + "/api/capture", data=payload, method="POST")  # noqa: S310 - local test server

    def test_commands_require_token(self):
        request = self.capture_request(b"{}")
        with self.assertRaises(HTTPError) as error:
            self.open_local(request)
        self.assertEqual(error.exception.code, 403)
        self.assertEqual(self.server.simulation.started, [])
        request.add_header("X-Simulation-Token", self.server.token)
        with self.open_local(request) as response:
            self.assertTrue(json.load(response)["ok"])
        self.assertEqual(self.server.simulation.started, [("capture", False)])

    def test_invalid_json_does_not_start_job(self):
        request = self.capture_request(b"{")
        request.add_header("X-Simulation-Token", self.server.token)
        with self.assertRaises(HTTPError) as error:
            self.open_local(request)
        self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.server.simulation.started, [])


class CameraCommandTests(unittest.TestCase):
    def test_browser_hardware_is_visual_only(self):
        with World(load_config()) as world:
            joints = world.q.copy()
            optical_pose = world.camera_pose().copy()
            collision = world.collision_current()
            camera = mujoco.MjvCamera()
            set_camera_preset(camera, "home")
            option = mujoco.MjvOption()
            option.geomgroup[3:] = 0
            option.geomgroup[4] = 1
            with mujoco.Renderer(world.model, width=700, height=700) as renderer:
                update_scene(renderer, world, camera, option)
                objects = {
                    geom.objid: geom
                    for geom in (renderer.scene.geoms[i] for i in range(renderer.scene.ngeom))
                    if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM
                }
                self.assertEqual(objects[world.model.geom("col_camera_housing").id].rgba[3], 0)
                for name in ("vis_mount_plate", "vis_d405_housing", "vis_d405_face", "vis_d405_lens"):
                    geom = world.model.geom(name)
                    self.assertEqual(geom.group[0], 4)
                    self.assertEqual(geom.contype[0], 0)
                    self.assertEqual(geom.conaffinity[0], 0)
                    self.assertGreater(objects[geom.id].rgba[3], 0)
            np.testing.assert_array_equal(world.q, joints)
            np.testing.assert_array_equal(world.camera_pose(), optical_pose)
            self.assertEqual(world.collision_current(), collision)

    def test_camera_movement_is_bounded_and_finite(self):
        simulation = Simulation.__new__(Simulation)
        simulation.lock = threading.Lock()
        simulation.pending_camera = None
        simulation.move_camera("rotate", 0.1, -0.2)
        self.assertEqual(simulation.pending_camera, ("rotate", 0.1, -0.2))
        for action, dx, dy in (("bad", 0, 0), ("rotate", float("nan"), 0), ("zoom", 0, 2), ("pan", True, 0)):
            with self.subTest(action=action, dx=dx, dy=dy), self.assertRaises(ValueError):
                simulation.move_camera(action, dx, dy)

    def test_camera_movements_accumulate_before_render(self):
        simulation = Simulation.__new__(Simulation)
        simulation.lock = threading.Lock()
        simulation.pending_camera = None
        simulation.move_camera("rotate", 0.1, 0.2)
        simulation.move_camera("rotate", 0.2, -0.1)
        action, dx, dy = simulation.pending_camera
        self.assertEqual(action, "rotate")
        self.assertAlmostEqual(dx, 0.3)
        self.assertAlmostEqual(dy, 0.1)

        twin = LiveTwin({}, source=None)
        twin.thread = mock.Mock()
        twin.move_camera("pan", 0.1, 0.2)
        twin.move_camera("pan", 0.2, -0.1)
        action, dx, dy = twin.pending_camera
        self.assertEqual(action, "pan")
        self.assertAlmostEqual(dx, 0.3)
        self.assertAlmostEqual(dy, 0.1)
        self.assertTrue(twin.camera_event.is_set())


class TelemetryTests(unittest.TestCase):
    def test_fragmented_responses_use_only_read_commands(self):
        connection = mock.MagicMock()
        connection.__enter__.return_value = connection
        connection.recv.side_effect = [
            b"state_",
            b"check:1",
            b"check_running:0",
            b"get_angles:[1,2,",
            b"3,4,5,6]",
            b"get_coords:[100,200,",
            b"300,180,0,90]",
        ]
        with mock.patch("viewpoint.robot.telemetry.socket.create_connection", return_value=connection):
            sample = RoboFlowTelemetry("robot").read()
        self.assertEqual(sample["joints_deg"], [1, 2, 3, 4, 5, 6])
        self.assertEqual(sample["tcp_pose"], [100, 200, 300, 180, 0, 90])
        self.assertFalse(sample["moving"])
        self.assertEqual(
            [call.args[0] for call in connection.sendall.call_args_list],
            [b"state_check()\n", b"check_running()\n", b"get_angles()\n", b"get_coords()\n"],
        )

    def test_disabled_robot_feedback_is_rejected(self):
        connection = mock.MagicMock()
        connection.__enter__.return_value = connection
        connection.recv.side_effect = [
            b"state_check:0",
            b"check_running:0",
            b"get_angles:[0,0,0,0,0,0]",
            b"get_coords:[100,200,300,180,0,90]",
        ]
        with (
            mock.patch("viewpoint.robot.telemetry.socket.create_connection", return_value=connection),
            self.assertRaisesRegex(RuntimeError, "disabled"),
        ):
            RoboFlowTelemetry("robot").read()

    def test_invalid_tcp_feedback_is_rejected(self):
        for coords in (b"[1,2,3]", b"[1,2,3,4,5,NaN]", b"[1,2,3,4,5,true]"):
            with self.subTest(coords=coords):
                connection = mock.MagicMock()
                connection.__enter__.return_value = connection
                connection.recv.side_effect = [
                    b"state_check:1",
                    b"check_running:0",
                    b"get_angles:[1,2,3,4,5,6]",
                    b"get_coords:" + coords,
                ]
                with (
                    mock.patch("viewpoint.robot.telemetry.socket.create_connection", return_value=connection),
                    self.assertRaisesRegex(ValueError, "TCP feedback"),
                ):
                    RoboFlowTelemetry("robot").read()

    def test_stale_feedback_is_explicit(self):
        twin = LiveTwin({}, source=None, stale_after=1)
        twin.state.update(status="live", message="Read-only joint feedback")
        twin.last_received = monotonic() - 2
        self.assertEqual(twin.snapshot()["status"], "stale")
        self.assertIn("frozen", twin.snapshot()["message"])

    def test_one_connection_is_reused_for_every_read(self):
        connection = mock.MagicMock()
        connection.recv.side_effect = [
            b"state_check:1",
            b"check_running:0",
            b"get_angles:[1,2,3,4,5,6]",
            b"get_coords:[100,200,300,180,0,90]",
            b"state_check:1",
            b"check_running:0",
            b"get_angles:[1,2,3,4,5,7]",
            b"get_coords:[101,200,300,180,0,90]",
        ]
        with mock.patch("viewpoint.robot.telemetry.socket.create_connection", return_value=connection) as connect:
            source = RoboFlowTelemetry("robot")
            first = source.read()
            second = source.read()
        connect.assert_called_once()
        self.assertEqual(source.connections, 1)
        self.assertEqual(len(connection.sendall.call_args_list), 8)
        self.assertEqual(first["joints_deg"][-1], 6)
        self.assertEqual(second["joints_deg"][-1], 7)

    def test_failed_read_closes_and_reconnects(self):
        broken = mock.MagicMock()
        broken.recv.side_effect = OSError("link lost")
        healthy = mock.MagicMock()
        healthy.recv.side_effect = [
            b"state_check:1",
            b"check_running:0",
            b"get_angles:[1,2,3,4,5,6]",
            b"get_coords:[100,200,300,180,0,90]",
        ]
        with mock.patch("viewpoint.robot.telemetry.socket.create_connection", side_effect=[broken, healthy]) as connect:
            source = RoboFlowTelemetry("robot")
            with self.assertRaises(OSError):
                source.read()
            sample = source.read()
        self.assertEqual(connect.call_count, 2)
        broken.close.assert_called_once()
        self.assertEqual(sample["tcp_pose"], [100, 200, 300, 180, 0, 90])

    def test_disabled_feedback_keeps_the_connection_open(self):
        connection = mock.MagicMock()
        connection.recv.side_effect = [
            b"state_check:0",
            b"check_running:0",
            b"get_angles:[0,0,0,0,0,0]",
            b"get_coords:[0,0,0,0,0,0]",
        ]
        with mock.patch("viewpoint.robot.telemetry.socket.create_connection", return_value=connection) as connect:
            source = RoboFlowTelemetry("robot")
            with self.assertRaisesRegex(RuntimeError, "disabled"):
                source.read()
        connect.assert_called_once()
        connection.close.assert_not_called()

    def test_retry_backoff_grows_and_is_capped(self):
        self.assertEqual(retry_delay(1.0, 0), 1.0)
        self.assertEqual(retry_delay(1.0, 1), 2.0)
        self.assertEqual(retry_delay(1.0, 3), 8.0)
        self.assertEqual(retry_delay(1.0, 20, cap=30.0), 30.0)
        self.assertEqual(retry_delay(2.0, 0), 2.0)

    def test_host_candidates_are_tried_in_order(self):
        healthy = mock.MagicMock()
        healthy.recv.side_effect = [
            b"state_check:1",
            b"check_running:0",
            b"get_angles:[1,2,3,4,5,6]",
            b"get_coords:[100,200,300,180,0,90]",
        ]
        with mock.patch(
            "viewpoint.robot.telemetry.socket.create_connection", side_effect=[OSError("unreachable"), healthy]
        ) as connect:
            source = RoboFlowTelemetry("10.0.0.9, raspberrypi.local")
            self.assertEqual(source.hosts, ["10.0.0.9", "raspberrypi.local"])
            source.read()
        self.assertEqual(source.host, "raspberrypi.local")
        self.assertEqual(connect.call_count, 2)


if __name__ == "__main__":
    unittest.main()
