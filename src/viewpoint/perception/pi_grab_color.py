#!/usr/bin/env python3
"""Grab one D405 colour frame. Read-only: no robot and no OpenCV dependency."""

from __future__ import annotations

import argparse
import os
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from viewpoint.core.types import ImageArray


def grab(width: int, height: int, frames: int) -> ImageArray:
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
    pipeline.start(config)
    image = None
    try:
        for _ in range(frames):
            frameset = pipeline.wait_for_frames()
            color = frameset.get_color_frame()
            if color:
                image = np.asanyarray(color.get_data()).copy()
    finally:
        pipeline.stop()
    if image is None:
        raise RuntimeError("no colour frame")
    return image


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--frames", type=int, default=15)
    parser.add_argument("--tag", default="frame")
    parser.add_argument("--out", default=os.path.expanduser("~/realsense_ws/data/handeye_fk"))
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    image = grab(args.width, args.height, args.frames)
    path = os.path.join(args.out, f"{args.tag}.png")
    try:
        import cv2

        cv2.imwrite(path, image)
    except ImportError:
        from PIL import Image

        Image.fromarray(image[:, :, ::-1]).save(path)
    print(path)


if __name__ == "__main__":
    main()
