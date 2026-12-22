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
            "acquisition/report.html",
            "py.typed",
            "configs/default.json",
            "assets/mycobot_pro_630/base.obj",
            "configs/robot_config.example.json",
            "perception/config.json",
        ):
            self.assertTrue((package / name).is_file(), name)

    def test_installed_service_and_command_entry_points(self):
        from viewpoint.gui.providers import service
        from viewpoint.interfaces import interface
        from viewpoint.service import simulation, workstation

        self.assertIs(service("simulation"), simulation)
        self.assertIs(service("workstation"), workstation)
        for name, module in (
            ("viewpoint-web", "viewpoint.gui.web.app"),
            ("viewpoint-desktop", "viewpoint.gui.desktop.app"),
            ("pro630-workstation", "viewpoint.gui.desktop.workstation.app"),
        ):
            with self.subTest(command=name):
                self.assertEqual(interface(name).__module__, module)

    def test_remote_capture_uses_one_validated_transport(self):
        from viewpoint.acquisition.real_capture import RemoteCapture

        with (
            TemporaryDirectory() as tmp,
            patch("shutil.which", side_effect=lambda name: f"/bin/{name}"),
            patch("viewpoint.acquisition.real_capture.subprocess.run") as run,
        ):
            capture = RemoteCapture("pi@camera", "/opt/grab.py", "~/images", tmp)
            for bad in ("../outside", "two words", "", "-option"):
                with self.subTest(tag=bad), self.assertRaises(ValueError):
                    capture.grab(bad)
            run.assert_not_called()
            self.assertEqual(capture.grab("pose_01"), Path(tmp) / "pose_01.png")
            self.assertEqual(run.call_count, 2)
            ssh, scp = run.call_args_list
            self.assertEqual(
                ssh.args[0], ["/bin/ssh", "pi@camera", "python3 /opt/grab.py --tag pose_01 --out ~/images"]
            )
            self.assertEqual(scp.args[0][2], "pi@camera:~/images/pose_01.png")
            self.assertTrue(all(call.kwargs["check"] and call.kwargs["timeout"] == 60 for call in (ssh, scp)))

    def test_mismatched_export_is_rejected_before_world_creation(self):
        from viewpoint.acquisition.verify_results import verify

        with TemporaryDirectory() as tmp, patch("viewpoint.acquisition.verify_results.World") as world:
            root = Path(tmp)
            (root / "config.json").write_text('{"extends":"default"}', encoding="utf-8")
            (root / "views.json").write_text("[]", encoding="utf-8")
            (root / "summary.json").write_text(
                '{"engine":"mujoco","robot_model":"myCobot Pro 630","accepted_total":1}', encoding="utf-8"
            )
            with self.assertRaisesRegex(ValueError, "count mismatch"):
                verify(root)
            world.assert_not_called()
