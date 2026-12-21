import json
import sys
from contextlib import nullcontext
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import viewpoint
from viewpoint.gui.desktop.workstation.settings import (
    ROBOT_ADVANCED_FIELDS,
    read_camera_setup,
    read_preferences,
    read_robot_config,
)
from viewpoint.robot.controller import Settings
from viewpoint.robot.desktop import Workstation
from viewpoint.robot.workcell import read_planning_config, set_camera_config


def field(value):
    return Mock(get=Mock(return_value=str(value)))


class DesktopSettingsTests(TestCase):
    def test_plan_with_empty_tray_height_opens_side_view_without_arming_editor(self):
        window = object.__new__(Workstation)
        window.future = None
        window.tray_z = field("")
        window.cloud = SimpleNamespace(scene=object(), food=object(), tray=object(), food_z_confirmed=True)
        window.steps, window.root, window.pick_tray_button, window.plan_status = Mock(), Mock(), Mock(), Mock()
        window.scene_step = "scene"
        window.show_cloud_axis, window.select_tool, window.error, window._invalidate = Mock(), Mock(), Mock(), Mock()
        with patch("viewpoint.gui.desktop.workstation.app.make_plan") as make_plan:
            window.plan_views()
        make_plan.assert_not_called()
        window.steps.select.assert_called_once_with("scene")
        window.show_cloud_axis.assert_called_once_with(2)
        window.select_tool.assert_not_called()
        window.error.assert_called_once_with(
            "Enter Tray surface Z (mm). Use Scene → Pick tray Z to click the tray surface or type its height."
        )

    def test_leaving_scene_disables_roi_tool_and_returning_does_not_arm_it(self):
        window = object.__new__(Workstation)
        window.steps, window.tray_height_entry = Mock(), Mock()
        window.scene_step = "scene"
        window.cloud = SimpleNamespace(mode="food")
        window.cloud.tool = Mock(side_effect=lambda mode: setattr(window.cloud, "mode", mode))
        window.steps.select.return_value = "plan"
        window.scene_tab_changed(None)
        window.cloud.tool.assert_called_once_with(None)
        window.tray_height_entry.configure.assert_called_once_with(state="disabled")
        window.steps.select.return_value = "scene"
        window.scene_tab_changed(None)
        self.assertIsNone(window.cloud.mode)
        window.cloud.tool.assert_called_once_with(None)

    def test_changed_layer_heights_keep_tray_height_and_report_empty_rows(self):
        window = object.__new__(Workstation)
        window.tray_z = field(0)
        window.layer_rows = [(None, field(height), field(8)) for height in (300, 310, 320)]
        self.assertEqual(window.entered_layers(), [(300.0, 8), (310.0, 8), (320.0, 8)])
        self.assertEqual(window.planning_tray_height(), 0)
        window.layer_rows[1] = (None, field(""), field(8))
        with self.assertRaisesRegex(ValueError, "layer 2 Height"):
            window.entered_layers()

    def test_existing_roi_button_edits_and_missing_roi_button_draws(self):
        window = object.__new__(Workstation)
        window.cloud = SimpleNamespace(food=object(), tray=None)
        window.select_tool = Mock()
        window.select_box("food")
        window.select_box("tray")
        self.assertEqual([call.kwargs["new_box"] for call in window.select_tool.call_args_list], [False, True])

    def test_save_restores_settings_and_updates_existing_json_interfaces(self):
        window = object.__new__(Workstation)
        window.future = None
        window.error, window.status = Mock(), Mock()
        example = Path(viewpoint.__file__).parent / "configs/robot_config.example.json"
        window.robot_config = json.loads(example.read_text(encoding="utf-8"))
        window.host, window.speed, window.axes = field("robot.local"), field(20), field("ZYX")
        window.robot_options = {key: field(window.robot_config[key]) for key in ROBOT_ADVANCED_FIELDS}
        window.intrinsics = {
            key: field(value) for key, value in dict(width=640, height=480, fx=455, fy=456, cx=319.5, cy=239.5).items()
        }
        window.depth_limits = [field(120), field(580)]
        window.layer_rows = [(None, field(300), field(3)), (None, field(430), field(2))]
        window.sampling_fields = {"min_axis_angle_deg": field(7)}
        window.serial, window.output = field("CAM123"), field("outputs/site_1")
        window.matrix_unit, window.cloud_unit, window.cloud_transform = field("mm"), field("m"), None

        with TemporaryDirectory() as directory:
            robot, planning, preferences = (
                Path(directory) / name
                for name in (
                    "robot.json",
                    "planning.json",
                    "preferences.json",
                )
            )
            raw = read_planning_config()
            planning.write_text(json.dumps(raw), encoding="utf-8")
            window.config = str(robot)
            with patch.multiple(
                "viewpoint.gui.desktop.workstation.settings",
                PREFERENCES_PATH=preferences,
                read_planning_config=partial(read_planning_config, planning),
                set_camera_config=partial(set_camera_config, planning),
            ):
                window.save_settings()
            window.error.assert_not_called()
            saved = read_preferences(raw, preferences)
            self.assertEqual(saved["layers"], [[300.0, 3], [430.0, 2]])
            self.assertEqual(saved["sampling"], {"min_axis_angle_deg": 7.0})
            self.assertEqual(saved["cloud_unit"], "m")
            self.assertEqual(saved["serial"], "CAM123")
            settings = Settings.load(robot)
            self.assertEqual((settings.host, settings.speed, settings.axes), ("robot.local", 20, "ZYX"))
            camera = read_planning_config(planning)["camera"]
            self.assertEqual(camera["depth_range"], [120, 580])
            self.assertEqual(camera["rgb"]["fx"], 455)
            self.assertEqual(camera["T_FC"], raw["camera"]["T_FC"])

    def test_read_camera_prefills_serial_and_intrinsics_without_robot(self):
        serial = "CAM123"
        device = Mock()
        device.get_info.return_value = serial
        sdk = SimpleNamespace(
            context=Mock(return_value=Mock(query_devices=Mock(return_value=[device]))),
            camera_info=SimpleNamespace(serial_number="serial"),
        )
        stream = Mock()
        stream.capture.return_value = (
            {"rgb": dict(width=640, height=480, fx=450, fy=451, cx=319.5, cy=239.5, coeffs=[0.0] * 5)},
            {},
            None,
        )
        with (
            patch.dict(sys.modules, {"pyrealsense2": sdk}),
            patch(
                "viewpoint.gui.desktop.workstation.settings.open_realsense",
                return_value=nullcontext(stream),
            ) as camera,
        ):
            found, rgb = read_camera_setup("")
        self.assertEqual(found, serial)
        self.assertEqual(rgb["fy"], 451)
        camera.assert_called_once_with(serial)

    def test_basic_robot_file_gets_default_identity_frames_and_timing(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "basic.json"
            path.write_text('{"host":"robot.local","speed":15,"axes":"XYZ"}', encoding="utf-8")
            values = read_robot_config(path)
        settings = Settings.from_mapping(values)
        self.assertEqual(settings.T_F_tcp[3, 3], 1)
        self.assertEqual(settings.settle_s, 0.4)
