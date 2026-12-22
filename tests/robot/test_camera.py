import json
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from viewpoint.perception.camera import realsense_capture
from viewpoint.robot.controller import MotionArrival


def fake_frame(number, pixels):
    intrinsics = SimpleNamespace(
        width=pixels.shape[1],
        height=pixels.shape[0],
        fx=1.0,
        fy=1.0,
        ppx=0.5,
        ppy=0.5,
        model="none",
        coeffs=[0.0] * 5,
    )
    profile = Mock()
    profile.as_video_stream_profile.return_value = profile
    profile.get_intrinsics.return_value = intrinsics
    profile.fps.return_value = 30
    profile.format.return_value = "mock"
    profile.get_extrinsics_to.return_value = SimpleNamespace(
        rotation=[0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        translation=[0.02, 0.0, 0.0],
    )
    return Mock(
        profile=profile,
        get_data=Mock(return_value=pixels),
        get_frame_number=Mock(return_value=number),
        get_units=Mock(return_value=0.001),
        get_timestamp=Mock(return_value=number * 33.0),
        get_frame_timestamp_domain=Mock(return_value="hardware_clock"),
    )


def fake_frames(rgb_number, depth_number, value):
    rgb = fake_frame(rgb_number, np.full((2, 3, 3), value, dtype=np.uint8))
    depth = fake_frame(depth_number, np.full((1, 2), value * 100, dtype=np.uint16))
    return Mock(get_color_frame=Mock(return_value=rgb), get_depth_frame=Mock(return_value=depth))


class CameraTests(unittest.TestCase):
    def setUp(self):
        try:
            from PIL import Image
        except ImportError:
            self.skipTest("Requires the camera extra's Pillow dependency")
        self.image = Image
        self.sdk = Mock()
        self.pipeline = self.sdk.pipeline.return_value
        self.pipeline.start.return_value.get_device.return_value.get_info.return_value = "Fake RealSense"
        sdk_patch = patch.dict(sys.modules, {"pyrealsense2": self.sdk})
        sdk_patch.start()
        self.addCleanup(sdk_patch.stop)
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name) / "run"
        pose = np.eye(4).tolist()
        self.arrival = MotionArrival("h00_c0001", 0, pose, pose, 0.3, 0.0, 0.0)

    def test_waits_for_both_streams_and_preserves_depth_and_pose(self):
        baseline, reused_depth, fresh = fake_frames(3, 3, 10), fake_frames(4, 3, 20), fake_frames(5, 4, 30)
        self.pipeline.wait_for_frames.side_effect = [
            fake_frames(1, 1, 0),
            fake_frames(2, 2, 0),
            baseline,
            reused_depth,
            fresh,
        ]
        align = self.sdk.align.return_value
        aligned_pixels = np.full((2, 3), 3000, dtype=np.uint16)
        align.process.return_value.get_depth_frame.return_value = fake_frame(4, aligned_pixels)

        with realsense_capture("12345", self.output) as capture:
            capture(self.arrival)
        self.pipeline.stop.assert_called_once()
        align.process.assert_called_once_with(fresh)
        sample = self.output / self.arrival.id
        for filename, expected in [
            ("rgb.png", np.full((2, 3, 3), 30, dtype=np.uint8)),
            ("depth_z16.png", np.full((1, 2), 3000, dtype=np.uint16)),
            ("depth_aligned_z16.png", aligned_pixels),
        ]:
            with self.image.open(sample / filename) as image:
                np.testing.assert_array_equal(np.asarray(image), expected)
        metadata = json.loads((sample / "metadata.json").read_text())
        self.assertEqual(metadata["robot"]["T_BC_actual"], self.arrival.T_BC_actual)
        self.assertEqual(metadata["camera"]["rgb"]["frame_number"], 5)
        self.assertEqual(metadata["camera"]["depth_scale_m"], 0.001)
        self.assertEqual(metadata["camera"]["T_CD"][0], [0.0, -1.0, 0.0, 0.02])

    def test_capture_failure_closes_camera_without_committing_sample(self):
        self.pipeline.wait_for_frames.side_effect = [
            fake_frames(1, 1, 0),
            fake_frames(2, 2, 0),
            RuntimeError("Camera disconnected"),
        ]
        with (
            self.assertRaisesRegex(RuntimeError, "Camera disconnected"),
            realsense_capture("12345", self.output) as capture,
        ):
            capture(self.arrival)
        self.pipeline.stop.assert_called_once()
        self.assertEqual(list(self.output.iterdir()), [])
