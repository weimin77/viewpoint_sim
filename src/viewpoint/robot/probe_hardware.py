"""Read Pro 630 joint feedback and/or capture a RealSense RGB-D frameset."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import time_ns
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence

    import pyrealsense2 as rs
    from numpy.typing import NDArray

    from viewpoint.core.types import Record


def read_joints(host: str) -> Record:
    from pymycobot import ElephantRobot

    robot = ElephantRobot(host, 5001)
    try:
        if not robot.start_client():
            raise RuntimeError("Could not connect to the Pro 630 RoboFlow TCP service")
        angles = np.asarray(robot.get_angles(), dtype=np.float64)
        if angles.shape != (6,) or not np.isfinite(angles).all() or np.array_equal(angles, robot.invalid_coords()):
            raise RuntimeError("Pro 630 returned invalid joint feedback")
        return {"joint_angles_sdk": angles.tolist(), "received_unix_ns": time_ns()}
    finally:
        robot.stop_client()


def intrinsics(profile: rs.video_stream_profile) -> Record:
    video = profile.as_video_stream_profile()
    k = video.get_intrinsics()
    return dict(
        width=k.width,
        height=k.height,
        fx=k.fx,
        fy=k.fy,
        cx=k.ppx,
        cy=k.ppy,
        distortion=str(k.model),
        coeffs=list(k.coeffs),
        fps=video.fps(),
        format=str(video.format()),
    )


def capture_frames(serial: str) -> tuple[Record, dict[str, NDArray[np.generic]]]:
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    # Request pixel formats and let the SDK resolve a compatible stream profile.
    config.enable_stream(rs.stream.color, 0, 0, rs.format.rgb8, 0)
    config.enable_stream(rs.stream.depth, 0, 0, rs.format.z16, 0)
    profile = pipeline.start(config)
    try:
        frames = pipeline.wait_for_frames(5000)
        received = time_ns()
        rgb = frames.get_color_frame()
        depth = frames.get_depth_frame()
        if not rgb or not depth:
            raise RuntimeError("RealSense did not return both RGB and depth")
        aligned = rs.align(rs.stream.color).process(frames).get_depth_frame()
        if not aligned:
            raise RuntimeError("RealSense could not align depth to RGB")
        extrinsics = depth.profile.get_extrinsics_to(rgb.profile)
        T_CD = np.eye(4)
        T_CD[:3, :3] = np.reshape(extrinsics.rotation, (3, 3), order="F")
        T_CD[:3, 3] = extrinsics.translation
        device = profile.get_device()
        metadata = dict(
            device=device.get_info(rs.camera_info.name),
            serial=serial,
            rgb=intrinsics(rgb.profile),
            depth=intrinsics(depth.profile),
            depth_aligned=intrinsics(aligned.profile),
            T_CD=T_CD.tolist(),
            depth_scale_m=float(depth.get_units()),
            rgb_timestamp_ms=rgb.get_timestamp(),
            depth_timestamp_ms=depth.get_timestamp(),
            rgb_timestamp_domain=str(rgb.get_frame_timestamp_domain()),
            depth_timestamp_domain=str(depth.get_frame_timestamp_domain()),
            received_unix_ns=received,
        )
        arrays = dict(
            rgb=np.array(rgb.get_data()),
            depth_z16=np.array(depth.get_data()),
            depth_aligned_z16=np.array(aligned.get_data()),
        )
        return metadata, arrays
    finally:
        pipeline.stop()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-host", help="Pro 630 RoboFlow TCP host")
    parser.add_argument("--camera-serial", help="RealSense device serial number")
    parser.add_argument("--output", required=True, type=Path, help="New output directory")
    args = parser.parse_args(argv)
    if not (args.robot_host or args.camera_serial):
        parser.error("select at least one device with --robot-host or --camera-serial")

    metadata = {}
    try:
        if args.output.exists():
            raise FileExistsError(f"Output already exists: {args.output}")
        if args.robot_host:
            metadata["robot"] = read_joints(args.robot_host)
        if args.camera_serial:
            metadata["camera"], arrays = capture_frames(args.camera_serial)
        args.output.mkdir(parents=True)
        if args.camera_serial:
            np.savez_compressed(
                args.output / "rgbd.npz",
                rgb=arrays["rgb"],
                depth_z16=arrays["depth_z16"],
                depth_aligned_z16=arrays["depth_aligned_z16"],
            )
        (args.output / "metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Hardware probe failed: {exc}\n")
    print(args.output)
    return 0


if __name__ == "__main__":
    main()
