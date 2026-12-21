"""Public API, CLI and package data checks for source and wheel installs."""

import subprocess
import sys
from contextlib import chdir
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from viewpoint import cli
from viewpoint.planning.config import BUNDLED_CONFIG_PATH, DEFAULT_CONFIG_PATH, load_config
from viewpoint.robot.workcell import read_planning_config, set_camera_config


class PackageTests(TestCase):
    def test_planning_does_not_load_simulator_or_hardware(self):
        subprocess.run(
            [
                sys.executable,
                "-c",
                """import sys
import viewpoint
assert "numpy" not in sys.modules
from viewpoint import ViewpointPlanner, get_motion_points, compose_camera_mount
assert not {"mujoco", "tkinter", "pymycobot", "pyrealsense2", "cv2"} & sys.modules.keys()
""",
            ],
            check=True,
        )

    def test_workstation_edits_only_local_copy(self):
        with TemporaryDirectory() as tmp, chdir(tmp):
            original = BUNDLED_CONFIG_PATH.read_bytes()
            self.assertIn("camera", read_planning_config())
            self.assertFalse(DEFAULT_CONFIG_PATH.exists())
            set_camera_config(depth_range=[120, 580])
            self.assertEqual(read_planning_config()["camera"]["depth_range"], [120, 580])
            self.assertEqual(load_config()["camera"]["depth_range_m"], [0.12, 0.58])
            self.assertEqual(BUNDLED_CONFIG_PATH.read_bytes(), original)

    def test_simulate_routes_to_offline_run(self):
        with patch("viewpoint.simulation.cli.main", return_value=0) as run:
            self.assertEqual(cli.main(["simulate", "--headless"]), 0)
            run.assert_called_once_with(["run", "--headless"])

    def test_resources(self):
        package = Path(cli.__file__).parent
        for name in (
            "gui/web/web.html",
            "configs/default.json",
            "assets/mycobot_pro_630/base.obj",
            "configs/robot_config.example.json",
            "perception/config.json",
        ):
            self.assertTrue((package / name).is_file(), name)
