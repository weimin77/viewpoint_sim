"""Capture a RealSense RGB-D pair at each settled robot pose."""

from __future__ import annotations

import json
from contextlib import contextmanager
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, time_ns
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator
    from types import ModuleType
    from typing import Any

    import pyrealsense2 as rs
    from numpy.typing import NDArray

    from viewpoint.core.types import ImageArray, Record
    from viewpoint.robot.controller import MotionArrival


def resolve_serial(serial: str | None) -> str:
    """Use the requested camera or auto-select the sole connected device."""
    if serial:
        return serial
    try:
        import pyrealsense2 as rs
    except ImportError as error:
        raise RuntimeError("Install the [camera] extra") from error

    devices = [device.get_info(rs.camera_info.serial_number) for device in rs.context().query_devices()]
    if len(devices) != 1:
        hint = ", ".join(devices) if devices else "none"
        raise ValueError(f"Enter the RealSense serial number. Detected: {hint}")
    return devices[0]


def _stream_metadata(frame: rs.frame) -> Record:
    video = frame.profile.as_video_stream_profile()
    intrinsics = video.get_intrinsics()
    return {
        "width": intrinsics.width,
        "height": intrinsics.height,
        "fx": intrinsics.fx,
        "fy": intrinsics.fy,
        "cx": intrinsics.ppx,
        "cy": intrinsics.ppy,
        "distortion": str(intrinsics.model),
        "coeffs": list(intrinsics.coeffs),
        "fps": video.fps(),
        "format": str(video.format()),
        "frame_number": frame.get_frame_number(),
        "timestamp_ms": frame.get_timestamp(),
        "timestamp_domain": str(frame.get_frame_timestamp_domain()),
    }


def _fresh_frames(pipeline: rs.pipeline) -> tuple[rs.composite_frame, rs.frame, rs.depth_frame]:
    # Consume the pending frameset, then require both streams to advance.
    deadline = monotonic() + 5
    baseline = None
    while (remaining_ms := int((deadline - monotonic()) * 1000)) > 0:
        frames = pipeline.wait_for_frames(remaining_ms)
        rgb, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not rgb or not depth:
            continue
        numbers = (rgb.get_frame_number(), depth.get_frame_number())
        if baseline is None:
            baseline = numbers
        elif numbers[0] > baseline[0] and numbers[1] > baseline[1]:
            return frames, rgb, depth
    raise TimeoutError("RealSense did not deliver a fresh RGB-D pair within 5 seconds")


class RealSenseStream:
    def __init__(self, sdk: ModuleType, pipeline: rs.pipeline, profile: rs.pipeline_profile, serial: str) -> None:
        self.sdk = sdk
        self.pipeline = pipeline
        self.serial = serial
        self.name = profile.get_device().get_info(sdk.camera_info.name)
        self.align = sdk.align(sdk.stream.color)
        self.pointcloud = None

    def capture(
        self, *, point_cloud: bool = False
    ) -> tuple[Record, dict[str, NDArray[Any]], tuple[NDArray[Any], ImageArray] | None]:
        frames, rgb, depth = _fresh_frames(self.pipeline)
        received = time_ns()
        aligned = self.align.process(frames).get_depth_frame()
        if not aligned:
            raise RuntimeError("RealSense could not align depth to RGB")
        extrinsics = depth.profile.get_extrinsics_to(rgb.profile)
        T_CD = np.eye(4)
        T_CD[:3, :3] = np.reshape(extrinsics.rotation, (3, 3), order="F")
        T_CD[:3, 3] = extrinsics.translation
        metadata = {
            "device": self.name,
            "serial": self.serial,
            "received_unix_ns": received,
            "rgb": _stream_metadata(rgb),
            "depth": _stream_metadata(depth),
            "depth_aligned": _stream_metadata(aligned),
            "T_CD": T_CD.tolist(),
            "depth_scale_m": float(depth.get_units()),
        }
        rgb_pixels = np.array(rgb.get_data())
        images = {
            "rgb": rgb_pixels,
            "depth_z16": np.array(depth.get_data()),
            "depth_aligned_z16": np.array(aligned.get_data()),
        }
        cloud = None
        if point_cloud:
            if self.pointcloud is None:
                self.pointcloud = self.sdk.pointcloud()
            self.pointcloud.map_to(rgb)
            points = self.pointcloud.calculate(depth)
            xyz = np.asarray(points.get_vertices()).view(np.float32).reshape(-1, 3)
            uv = np.asarray(points.get_texture_coordinates()).view(np.float32).reshape(-1, 2)
            valid = (
                np.isfinite(xyz).all(axis=1)
                & (xyz[:, 2] > 0)
                & np.isfinite(uv).all(axis=1)
                & ((uv >= 0) & (uv < 1)).all(axis=1)
            )
            h, w = rgb_pixels.shape[:2]
            pixels = (uv[valid] * [w, h]).astype(int)
            cloud = xyz[valid], rgb_pixels[pixels[:, 1], pixels[:, 0]]
        return metadata, images, cloud


@contextmanager
def open_realsense(serial: str | None, *, rgb_size: tuple[int, int] | None = None) -> Iterator[RealSenseStream]:
    try:
        import pyrealsense2 as rs
    except ImportError as error:
        raise RuntimeError("Install the [camera] extra") from error

    serial = resolve_serial(serial)
    pipeline, config = rs.pipeline(), rs.config()
    config.enable_device(serial)
    width, height = (0, 0) if rgb_size is None else rgb_size
    config.enable_stream(rs.stream.color, width, height, rs.format.rgb8, 0)
    config.enable_stream(rs.stream.depth, 0, 0, rs.format.z16, 0)
    profile = pipeline.start(config)
    try:
        stream = RealSenseStream(rs, pipeline, profile, serial)
        _fresh_frames(pipeline)
        yield stream
    finally:
        pipeline.stop()


def save_capture(
    output: Path, arrival: MotionArrival, camera_metadata: Record, images: dict[str, NDArray[Any]]
) -> None:
    from PIL import Image

    with TemporaryDirectory(dir=output) as staging:
        sample = Path(staging)
        for name, pixels in images.items():
            Image.fromarray(pixels).save(sample / f"{name}.png")
        metadata = {"robot": asdict(arrival), "camera": camera_metadata}
        (sample / "metadata.json").write_text(
            json.dumps(metadata, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        sample.rename(output / arrival.id)


@contextmanager
def realsense_capture(serial: str, output_dir: str | Path) -> Iterator[Callable[[MotionArrival], None]]:
    """Open one camera and yield a synchronous MotionArrival callback."""
    output = Path(output_dir)
    if output.exists():
        raise FileExistsError(f"Capture output already exists: {output}")
    with open_realsense(serial) as stream:
        output.mkdir(parents=True)

        def capture(arrival: MotionArrival) -> None:
            try:
                metadata, images, _ = stream.capture()
                save_capture(output, arrival, metadata, images)
            except (Exception, KeyboardInterrupt) as error:
                error.add_note(f"RealSense capture for candidate {arrival.id}")
                raise

        yield capture
