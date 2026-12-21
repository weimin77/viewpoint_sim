import json
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from viewpoint.gui.desktop.workstation.cloud_view import pose_frustums
from viewpoint.perception.cloud_io import read_cloud
from viewpoint.planning.config import BUNDLED_CONFIG_PATH, mount_transform, validate_config
from viewpoint.robot.controller import RoboFlow, Settings
from viewpoint.robot.workcell import (
    Rectification,
    Scene,
    capture_scene,
    import_hand_eye,
    import_scene,
    make_plan,
    open_cloud_preview,
    save_cloud_file,
)

from .test_controller import FakeClock, FakeElephantRobot

RGB = {
    "width": 640,
    "height": 360,
    "fx": 337.2,
    "fy": 324.7,
    "cx": 319.5,
    "cy": 179.5,
    "coeffs": [0] * 5,
    "distortion": "distortion.none",
    "fps": 30,
}


def transform(rotvec, xyz):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


class WorkcellTests(TestCase):
    def test_import_updates_hand_eye_in_mm_without_touching_other_config(self):
        config = planning_config()
        matrix = transform([0, 0, 0.17], [0.02, -0.03, 0.05])
        with TemporaryDirectory() as directory:
            source = Path(directory) / "hand-eye.json"
            target = Path(directory) / "config.json"
            source.write_text(json.dumps({"T_FC": matrix.tolist()}), encoding="utf-8")
            target.write_text(json.dumps(config), encoding="utf-8")
            import_hand_eye(source, "m", config_path=target)
            active = json.loads(target.read_text(encoding="utf-8"))
            np.testing.assert_allclose(mount_transform(validate_config(active)), matrix)
            self.assertEqual(active["roi"], config["roi"])
            self.assertEqual(active["camera"]["rgb"], config["camera"]["rgb"])

    def test_scene_uses_depth_to_color_and_actual_flange_transform(self):
        base_flange = transform([0, 0, np.pi / 2], [0.1, 0.2, 0.3])
        depth_to_color = transform([0, 0, 0], [0.015, 0, 0])
        points = np.array([[0, 0, 0.1], [0.1, 0, 0.1], [0, 0.1, 0.1], [0.1, 0.1, 0.1]])
        colors = np.tile([10, 20, 30], (4, 1))
        robot = Mock()
        robot.read_flange.return_value = base_flange
        stream = Mock()
        stream.capture.return_value = (
            {"rgb": RGB, "T_CD": depth_to_color.tolist()},
            {"rgb": np.zeros((2, 3, 3), dtype=np.uint8)},
            (points, colors),
        )
        camera = Mock()
        camera.return_value.__enter__ = Mock(return_value=stream)
        camera.return_value.__exit__ = Mock(return_value=False)
        config = planning_config()
        config["camera"]["T_FC"] = transform([0, 0, 0], [50, 0, 0]).tolist()
        with TemporaryDirectory() as directory, patch("viewpoint.robot.workcell.open_realsense", camera):
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            scene = capture_scene(robot, "123", config_path=path)
        self.assertEqual(scene.planning_config, config)
        np.testing.assert_allclose(
            scene.xyz_mm, [[100, 265, 400], [100, 365, 400], [0, 265, 400], [0, 365, 400]], atol=1e-9
        )
        np.testing.assert_array_equal(scene.colors, colors)
        self.assertEqual(robot.read_flange.call_count, 2)

    def test_missing_hand_eye_in_json_stops_before_hardware_access(self):
        config = planning_config()
        config["camera"].pop("T_FC")
        robot = Mock()
        with TemporaryDirectory() as directory, patch("viewpoint.robot.workcell.open_realsense") as camera:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, r"camera\.T_FC"):
                capture_scene(robot, "123", config_path=path)
        robot.read_flange.assert_not_called()
        camera.assert_not_called()

    def test_camera_preview_reuses_stream_and_exports_the_selected_frame_in_rgb_coordinates(self):
        points = np.array([[0, 0, 0.1], [0.1, 0, 0.1], [0, 0.1, 0.1], [0.1, 0.1, 0.1]])
        colors = np.array([[10, 20, 30], [40, 50, 60], [0, 10, 20], [30, 40, 50]], dtype=np.uint8)
        T_CD = transform([0, 0, np.pi / 2], [0.015, 0, 0])
        stream = Mock()
        images = {"rgb": np.zeros((2, 2, 3), dtype=np.uint8)}
        stream.capture.side_effect = [
            ({"T_CD": T_CD.tolist()}, images, (frame, colors)) for frame in (points, points + [0, 0, 0.2])
        ]
        with (
            TemporaryDirectory() as directory,
            patch("viewpoint.robot.workcell.open_realsense", return_value=nullcontext(stream)) as camera,
        ):
            output = Path(directory) / "camera.ply"
            with open_cloud_preview(None, "123") as capture:
                selected = capture()
                later = capture()
            self.assertFalse(output.exists())
            self.assertEqual(stream.capture.call_count, 2)
            camera.assert_called_once_with("123")
            np.testing.assert_allclose(later.xyz_mm[:, 2], 300, atol=1e-9)
            save_cloud_file(output, selected, camera_frame=True)

            expected = [[15, 0, 100], [15, 100, 100], [-85, 0, 100], [-85, 100, 100]]
            xyz, rgb = read_cloud(output, "mm")
            np.testing.assert_allclose(xyz, expected, atol=1e-9)
            np.testing.assert_array_equal(rgb, colors)
            with self.assertRaisesRegex(ValueError, "Load T_B_cloud"):
                import_scene(output, "mm")
            matrix = transform([0, 0, 0], [10, -20, 30])
            registered = import_scene(output, "mm", matrix)
            np.testing.assert_allclose(registered.xyz_mm, np.array(expected) + [10, -20, 30], atol=1e-9)

    def test_save_workcell_frame_is_directly_importable_and_failed_write_preserves_file(self):
        scene = Scene(np.arange(12).reshape(4, 3), np.zeros((4, 3), dtype=np.uint8))
        with TemporaryDirectory() as directory:
            output = Path(directory) / "workcell.ply"
            save_cloud_file(output, scene, camera_frame=False)
            np.testing.assert_array_equal(import_scene(output, "mm").xyz_mm, scene.xyz_mm)
            original = output.read_bytes()

            def failed_write(path, *_args, **_kwargs):
                path.write_bytes(b"incomplete data")
                raise OSError("write interrupted")

            with patch("viewpoint.robot.workcell.write_ply", side_effect=failed_write):
                with self.assertRaisesRegex(OSError, "write interrupted"):
                    save_cloud_file(output, scene, camera_frame=False)
            self.assertEqual(output.read_bytes(), original)
            self.assertEqual(list(Path(directory).iterdir()), [output])

    def test_roi_and_per_layer_counts_feed_the_shared_planner(self):
        cfg, points, found = prepared_plan()
        self.assertEqual(dict(found), {0: 2, 1: 3})
        canonical = validate_config(cfg)
        self.assertAlmostEqual(mount_transform(canonical)[0, 3], 0.075)
        self.assertAlmostEqual(canonical["roi"]["tray_z_B_m"], 0.095)
        self.assertEqual(canonical["sampling"]["heights_above_tray_m"], [0.261, 0.36])
        for point in points:
            camera_z = point.candidate.T_BC_target[2][3]
            self.assertAlmostEqual(camera_z, 0.095 + [0.261, 0.36][point.height_index])

    def test_pose_summary_reports_when_small_sampling_bounds_leave_one_pose_per_layer(self):
        from viewpoint.gui.desktop.workstation.app import plan_summary

        scene = SimpleNamespace(rectification=Rectification(RGB), planning_config=planning_config())
        layers = [(261.0, 3), (360.0, 3), (420.0, 3)]
        food = np.array([[0.235, -0.080, 0.087], [0.465, 0.080, 0.121]])
        tray = np.array([[0.200, -0.115], [0.500, -0.115], [0.500, 0.115], [0.200, 0.115]])
        for scale, expected in ((1, 3), (1000, 9)):
            _, points, achieved = make_plan(
                scene,
                food * scale,
                tray * scale,
                0.087 * scale,
                layers,
                sampling={"min_axis_angle_deg": 6, "z_jitter": 0},
            )
            self.assertEqual(len(points), expected)
            summary = plan_summary(layers, achieved, tray * scale)
            self.assertIn(f"Generated {expected}/9 poses", summary)
            if scale == 1:
                self.assertIn("420 mm: 1/3", summary)
                self.assertIn("0.3 × 0.23 mm", summary)

    def test_imported_scene_uses_edited_intrinsics_and_shows_camera_orientation(self):
        scene = Scene(np.zeros((8, 3)), np.zeros((8, 3), dtype=np.uint8))
        food = np.array([[235, -80, 95], [465, 80, 165]])
        corners = [[200, -115], [500, 115], [500, -115], [200, 115]]
        intrinsics = {**RGB, "fx": 330, "fy": 320}
        with patch("viewpoint.robot.workcell.read_planning_config", return_value=planning_config()):
            raw, points, found = make_plan(
                scene, food, corners, 95.0, [(261.0, 2)], intrinsics=intrinsics, sampling={"x_B": [245, 475]}
            )
        self.assertEqual(found[0], 2)
        self.assertEqual(raw["camera"]["rgb"]["fx"], 330)
        self.assertEqual(raw["sampling"]["x_B"], [245, 475])
        frustums = pose_frustums(points, raw["camera"]["rgb"])
        for point, vertices in zip(points, frustums):
            camera = np.asarray(point.candidate.T_BC_target)
            np.testing.assert_allclose(vertices[0], camera[:3, 3] * 1000)
            distances = (vertices[1:] - vertices[0]) @ camera[:3, 2]
            np.testing.assert_allclose(distances, 55)

    def test_modified_brown_rectification_matches_sdk_projection(self):
        try:
            import pyrealsense2 as rs
        except ImportError:
            self.skipTest("Requires the camera extra")
        rgb = dict(RGB, distortion="distortion.modified_brown_conrady", coeffs=[0.12, -0.02, 0.002, -0.001, 0.015])
        rectification = Rectification(rgb)
        k = rectification.intrinsics
        native = rs.intrinsics()
        native.width, native.height = rgb["width"], rgb["height"]
        native.fx, native.fy, native.ppx, native.ppy = rgb["fx"], rgb["fy"], rgb["cx"], rgb["cy"]
        native.model, native.coeffs = rs.distortion.modified_brown_conrady, rgb["coeffs"]
        for x, y in [(0, 0), (159, 195), (639, 359)]:
            expected = rs.rs2_project_point_to_pixel(
                native,
                [(x - k["cx"]) / k["fx"], (y - k["cy"]) / k["fy"], 1.0],
            )
            np.testing.assert_allclose([m[y, x] for m in rectification.maps], expected, atol=1e-4)

    def test_workstation_run_saves_each_verified_candidate_and_plan(self):
        try:
            import cv2  # noqa: F401

            from viewpoint.gui.desktop.workstation.capture import collect
        except ImportError:
            self.skipTest("Requires the desktop extra and simulation assets")
        cfg, points, _ = prepared_plan(intrinsics={**RGB, "fx": 355, "fy": 350})
        camera = {
            "serial": "123",
            "rgb": RGB,
            "depth": RGB,
            "depth_aligned": RGB,
            "T_CD": np.eye(4).tolist(),
            "depth_scale_m": 0.001,
        }
        scene = Scene(np.zeros((4, 3)), np.zeros((4, 3), dtype=np.uint8))
        stream = Mock()
        images = {
            "rgb": np.zeros((360, 640, 3), dtype=np.uint8),
            "depth_aligned_z16": np.zeros((360, 640), dtype=np.uint16),
        }
        stream.capture.side_effect = lambda: (dict(camera), dict(images), None)
        client = FakeElephantRobot()
        client.get_angles = lambda: [0] * 6
        robot = RoboFlow(client, Settings("test.local", 10, "ZYX", np.eye(4), np.eye(4)))
        clock = FakeClock()
        events = []
        with (
            TemporaryDirectory() as temp,
            patch("viewpoint.gui.desktop.workstation.capture.open_realsense", return_value=nullcontext(stream)),
            patch.multiple("viewpoint.robot.controller", monotonic=clock.monotonic, sleep=clock.sleep),
        ):
            output = Path(temp) / "capture"
            arrivals = collect(
                robot, "123", output, scene, cfg, points, [2, 3], lambda name, value: events.append(name), Event()
            )
            self.assertEqual([arrival.id for arrival in arrivals], [point.id for point in points])
            self.assertEqual(events.count("image"), 5)
            for point in points:
                record = json.loads((output / point.id / "metadata.json").read_text())
                self.assertEqual(record["robot"]["id"], point.id)
                self.assertEqual(record["camera"]["rgb_rectified"]["fx"], 355)
                self.assertTrue((output / point.id / "rgb.png").is_file())
                self.assertTrue((output / point.id / "rgb_rectified.png").is_file())
            plan = json.loads((output / "plan.json").read_text())
            self.assertEqual(plan["counts_by_layer"], [2, 3])
            self.assertEqual(plan["points"][0]["T_BC_target"], points[0].candidate.T_BC_target)

    def test_incompatible_rgb_size_fails_before_walking(self):
        from viewpoint.gui.desktop.workstation.capture import collect

        cfg, points, _ = prepared_plan()
        camera = {
            "serial": "123",
            "rgb": {**RGB, "width": 848},
            "depth": RGB,
            "depth_aligned": RGB,
            "T_CD": np.eye(4).tolist(),
            "depth_scale_m": 0.001,
        }
        scene = Scene(np.zeros((4, 3)), np.zeros((4, 3), dtype=np.uint8))
        stream = Mock()
        stream.capture.return_value = (camera, {}, None)
        with (
            TemporaryDirectory() as temp,
            patch(
                "viewpoint.gui.desktop.workstation.capture.open_realsense", return_value=nullcontext(stream)
            ) as open_camera,
            patch("viewpoint.gui.desktop.workstation.capture.execute_connected") as execute,
        ):
            output = Path(temp) / "capture"
            with self.assertRaisesRegex(ValueError, "RGB resolution"):
                collect(Mock(), "123", output, scene, cfg, points, [2, 3], Mock(), Event())
            open_camera.assert_called_once_with("123", rgb_size=(640, 360))
            execute.assert_not_called()
            self.assertFalse(output.exists())


def planning_config():
    config = json.loads(BUNDLED_CONFIG_PATH.read_text(encoding="utf-8"))
    config["camera"]["T_FC"] = [[0, 0, 1, 75], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]]
    return config


def prepared_plan(intrinsics=None):
    scene = SimpleNamespace(rectification=Rectification(RGB), planning_config=planning_config())
    food = np.array([[235, -80, 95], [465, 80, 165]])
    corners = [[200, -115], [500, 115], [500, -115], [200, 115]]
    return make_plan(scene, food, corners, 95.0, [(261.0, 2), (360.0, 3)], intrinsics=intrinsics)
