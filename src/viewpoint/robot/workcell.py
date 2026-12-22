"""Point-cloud capture and planning for the physical acquisition workstation."""

from __future__ import annotations

import json
from collections import Counter
from contextlib import contextmanager
from copy import deepcopy
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory
from typing import TYPE_CHECKING, cast

import numpy as np
from scipy.spatial.transform import Rotation

from viewpoint.perception.camera import open_realsense, resolve_serial
from viewpoint.perception.cloud_geometry import ordered_tray_corners
from viewpoint.perception.cloud_io import read_cloud, write_ply
from viewpoint.planning import motion_points_from_config
from viewpoint.planning.config import (
    BUNDLED_CONFIG_PATH,
    DEFAULT_CONFIG_PATH,
    mount_transform,
    rigid_transform,
    validate_config,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Iterator, Sequence

    from numpy.typing import NDArray

    from viewpoint.core.types import FloatArray, ImageArray, Record
    from viewpoint.perception.camera import RealSenseStream
    from viewpoint.planning.planner import MotionPoint
    from viewpoint.robot.controller import RoboFlow

INTRINSICS_KEYS = ("width", "height", "fx", "fy", "cx", "cy")


def stream_signature(camera: Record) -> tuple[object, ...]:
    streams = tuple(
        (*(camera[stream][key] for key in (*INTRINSICS_KEYS, "fps", "distortion")), *camera[stream]["coeffs"])
        for stream in ("rgb", "depth", "depth_aligned")
    )
    return (*streams, camera["serial"], camera["T_CD"], camera["depth_scale_m"])


def read_planning_config(path: str | Path = DEFAULT_CONFIG_PATH) -> Record:
    if Path(path) == DEFAULT_CONFIG_PATH and not DEFAULT_CONFIG_PATH.exists():
        path = BUNDLED_CONFIG_PATH
    config = json.loads(Path(path).read_text(encoding="utf-8"))
    if config.get("units") not in ("mm", "mm_rad"):
        raise ValueError(f"{Path(path).name} must use millimeters")
    return dict(config)


def read_transform_file(path: str | Path, name: str) -> FloatArray:
    path = Path(path)
    if path.suffix.lower() == ".json":
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            group = data.get("camera", {}) if name == "T_FC" else {}
            data = data.get(name, group.get(name))
    else:
        data = np.loadtxt(path, delimiter="," if path.suffix.lower() == ".csv" else None)
    return rigid_transform(data, name)


def import_hand_eye(path: str | Path, units: str, *, config_path: str | Path = DEFAULT_CONFIG_PATH) -> Record:
    return set_camera_config(config_path, hand_eye=(read_transform_file(path, "T_FC"), units))


def set_camera_config(
    path: str | Path = DEFAULT_CONFIG_PATH,
    *,
    hand_eye: tuple[FloatArray, str] | None = None,
    intrinsics: Record | None = None,
    depth_range: list[float] | None = None,
) -> Record:
    path = Path(path)
    config = read_planning_config(path)
    camera = config["camera"]
    if hand_eye is not None:
        data, units = hand_eye
        transform = rigid_transform(data, "T_FC").copy()
        if units == "m":
            transform[:3, 3] *= 1000
        elif units != "mm":
            raise ValueError("Select the units of the hand-eye translation")
        camera.pop("T_FC_mm", None)
        camera["T_FC"] = transform.tolist()
    if intrinsics is not None:
        camera["rgb"] = checked_intrinsics(intrinsics)
    if depth_range is not None:
        camera.pop("depth_range_mm", None)
        camera.pop("depth_range_m", None)
        camera["depth_range"] = checked_depth_range(depth_range)
    write_json(path, config)
    return config


def write_json(path: str | Path, config: Record) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(config, stream, indent=2, allow_nan=False)
            stream.write("\n")
        if path.exists():
            temporary.chmod(path.stat().st_mode & 0o777)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def checked_depth_range(values: Sequence[float]) -> list[float]:
    near, far = map(float, values)
    if not np.isfinite([near, far]).all() or not 0 < near < far:
        raise ValueError("Depth limits must be positive with Near below Far")
    return [near, far]


def checked_intrinsics(rgb: Record) -> Record:
    width, height, fx, fy, cx, cy = (float(rgb[key]) for key in INTRINSICS_KEYS)
    if (
        not np.isfinite([width, height, fx, fy, cx, cy]).all()
        or min(width, height, fx, fy) <= 0
        or width % 1
        or height % 1
        or not (0 <= cx < width and 0 <= cy < height)
    ):
        raise ValueError("Enter positive image dimensions and focal lengths, and a principal point inside the image")
    return dict(width=int(width), height=int(height), fx=fx, fy=fy, cx=cx, cy=cy)


class Rectification:
    def __init__(self, rgb: Record, target: Record | None = None) -> None:
        native = checked_intrinsics(rgb)
        self.intrinsics = native.copy() if target is None else checked_intrinsics(target)
        self.maps = self.valid = None
        if target is not None and any(native[key] != self.intrinsics[key] for key in ("width", "height")):
            raise ValueError("RealSense RGB resolution differs from the planned image size")
        distorted = np.any(rgb["coeffs"])
        if not distorted and self.intrinsics == native:
            return
        model = rgb["distortion"].split(".")[-1] if distorted else "brown_conrady"
        if model not in ("brown_conrady", "modified_brown_conrady", "inverse_brown_conrady"):
            raise ValueError(f"Unsupported non-zero RGB distortion for planning: {model}")
        width, height = native["width"], native["height"]
        rows, cols = np.indices((height, width), dtype=np.float32)
        k = self.intrinsics
        nx, ny = (cols - k["cx"]) / k["fx"], (rows - k["cy"]) / k["fy"]
        coeffs = rgb["coeffs"] if distorted else (0.0,) * 5
        for zoom in [1.0] if target is not None else 1.05 ** np.arange(16):
            u, v = self._source_pixels(nx / zoom, ny / zoom, native, coeffs, model)
            valid = (u >= 0) & (u <= width - 1) & (v >= 0) & (v <= height - 1)
            if target is not None or valid.all():
                k.update(fx=float(k["fx"] * zoom), fy=float(k["fy"] * zoom))
                self.maps = u.astype(np.float32), v.astype(np.float32)
                self.valid = None if valid.all() else valid
                return
        raise ValueError("Could not construct a valid rectified RGB field of view")

    @staticmethod
    def _source_pixels(
        x: FloatArray, y: FloatArray, native: Record, coeffs: Sequence[float], model: str
    ) -> tuple[FloatArray, FloatArray]:
        k1, k2, p1, p2, k3 = coeffs
        r2 = x * x + y * y
        radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        sx, sy = x * radial, y * radial
        if model != "brown_conrady":
            x, y = sx, sy
        u = (sx + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)) * native["fx"] + native["cx"]
        v = (sy + 2 * p2 * x * y + p1 * (r2 + 2 * y * y)) * native["fy"] + native["cy"]
        return u, v

    def verify_food_coverage(self, points: list[MotionPoint]) -> None:
        if self.valid is None:
            return
        for point in points:
            projected = np.asarray(point.candidate.precheck.geometry["food_uv"])
            x0, y0 = np.floor(projected.min(axis=0)).astype(int)
            x1, y1 = np.ceil(projected.max(axis=0)).astype(int)
            height, width = self.valid.shape
            if x0 < 0 or y0 < 0 or x1 >= width or y1 >= height or not self.valid[y0 : y1 + 1, x0 : x1 + 1].all():
                raise ValueError(f"{point.id} projects food outside usable RGB pixels; check the entered intrinsics")

    def apply(
        self, pixels: NDArray[np.uint8] | NDArray[np.uint16], *, depth: bool = False
    ) -> NDArray[np.uint8] | NDArray[np.uint16]:
        if self.maps is None:
            return pixels
        import cv2

        interpolation = cv2.INTER_NEAREST if depth else cv2.INTER_LINEAR
        remapped = cv2.remap(pixels, *self.maps, interpolation)
        # OpenCV remap preserves the input pixel type.
        return cast("NDArray[np.uint8] | NDArray[np.uint16]", remapped)


@dataclass
class Scene:
    xyz_mm: FloatArray
    colors: ImageArray
    rgb: ImageArray | None = None
    camera: Record | None = None
    rectification: Rectification | None = None
    planning_config: Record | None = None


def import_scene(path: str | Path, units: str, T_B_cloud: FloatArray | None = None) -> Scene:
    xyz_mm, colors = read_cloud(path, units, allow_camera_frame=T_B_cloud is not None)
    if T_B_cloud is not None:
        transform = rigid_transform(T_B_cloud, "T_B_cloud")
        xyz_mm = xyz_mm @ transform[:3, :3].T + transform[:3, 3]
    return Scene(xyz_mm, colors)


def _workcell_calibration(config_path: str | Path | None = None) -> tuple[Record, FloatArray]:
    path = DEFAULT_CONFIG_PATH if config_path is None else Path(config_path)
    config = read_planning_config(path)
    if "T_FC" not in config["camera"] and "T_FC_mm" not in config["camera"]:
        raise ValueError(f"Set camera.T_FC to the measured hand-eye matrix in {path.name}")
    return config, mount_transform(validate_config(config))


def _capture_cloud_frame(stream: RealSenseStream, driver: RoboFlow, hand_eye: FloatArray) -> Scene | None:
    flange = driver.read_flange() if driver is not None else None
    camera, images, cloud = stream.capture(point_cloud=True)
    if cloud is None:
        raise RuntimeError("Missing point cloud")
    points, colors = cloud
    transform = np.asarray(camera["T_CD"])
    if driver is not None:
        assert_stationary(flange, driver.read_flange())
        transform = flange @ hand_eye @ transform
    if len(points) < 4:
        return None
    xyz_mm = (points @ transform[:3, :3].T + transform[:3, 3]) * 1000
    return Scene(xyz_mm, colors, images["rgb"], camera)


def capture_scene(driver: RoboFlow, serial: str | None, *, config_path: str | Path | None = None) -> Scene:
    """Capture the point cloud and keep its planning configuration for this run."""
    config, hand_eye = _workcell_calibration(config_path)
    with open_realsense(serial) as stream:
        scene = _capture_cloud_frame(stream, driver, hand_eye)
    if scene is None:
        raise RuntimeError("RealSense returned too few valid colored depth points")
    if scene.camera is None:
        raise RuntimeError("Missing camera metadata")
    scene.rectification = Rectification(scene.camera["rgb"])
    scene.planning_config = config
    return scene


@contextmanager
def open_cloud_preview(driver: RoboFlow, serial: str | None) -> Iterator[Callable[[], Scene | None]]:
    """Open one RealSense stream for successive point-cloud frames."""
    hand_eye = None if driver is None else _workcell_calibration()[1]
    with open_realsense(resolve_serial(serial)) as stream:
        yield partial(_capture_cloud_frame, stream, driver, hand_eye)


def save_cloud_file(path: str | Path, scene: Scene, *, camera_frame: bool) -> None:
    """Write the chosen frame at full resolution before replacing the destination."""
    path = Path(path)
    if path.suffix.lower() != ".ply":
        raise ValueError("Choose a .ply path for the captured point cloud")
    with TemporaryDirectory(dir=path.parent) as staging:
        pending = Path(staging) / path.name
        write_ply(pending, scene.xyz_mm, scene.colors, camera_frame=camera_frame)
        pending.replace(path)


def assert_stationary(before: FloatArray, after: FloatArray) -> None:
    translation = np.linalg.norm(before[:3, 3] - after[:3, 3])
    angle = Rotation.from_matrix(before[:3, :3].T @ after[:3, :3]).magnitude()
    if translation > 0.001 or angle > np.deg2rad(0.3):
        raise RuntimeError("Robot pose changed during capture; hold the robot still and retry")


def make_plan(
    scene: Scene,
    food_bounds: FloatArray,
    tray_xy: FloatArray,
    tray_z: float,
    layers: list[tuple[float, int]],
    *,
    intrinsics: Record | None = None,
    sampling: Record | None = None,
    depth_range: list[float] | None = None,
) -> tuple[Record, list[MotionPoint], Counter[int]]:
    if not np.isfinite(tray_z):
        raise ValueError("Set a finite tray surface height")
    xy = ordered_tray_corners(tray_xy)
    heights = [height for height, _ in layers]
    counts = [count for _, count in layers]
    if not heights or len(set(heights)) != len(heights):
        raise ValueError("Enter distinct, positive layer heights")
    cfg = deepcopy(scene.planning_config) if scene.planning_config is not None else read_planning_config()
    if "T_FC" not in cfg["camera"] and "T_FC_mm" not in cfg["camera"]:
        raise ValueError("Import a hand-eye matrix before generating poses")
    for key in ("depth", "T_CD", "T_CD_mm"):
        cfg["camera"].pop(key, None)
    cfg["camera"]["aligned_to_rgb"] = True
    if intrinsics is None:
        intrinsics = scene.rectification.intrinsics if scene.rectification is not None else cfg["camera"]["rgb"]
    cfg["camera"]["rgb"] = checked_intrinsics(intrinsics)
    if depth_range is not None:
        cfg["camera"].pop("depth_range_mm", None)
        cfg["camera"].pop("depth_range_m", None)
        cfg["camera"]["depth_range"] = checked_depth_range(depth_range)
    cfg["roi"].update(
        food_min_B=food_bounds[0].tolist(),
        food_max_B=food_bounds[1].tolist(),
        tray_corners_B=np.column_stack((xy, [tray_z] * 4)).tolist(),
        tray_z_B=tray_z,
    )
    cfg["sampling"].update(
        x_B=[float(np.min(xy[:, 0])), float(np.max(xy[:, 0]))],
        y_B=[float(np.min(xy[:, 1])), float(np.max(xy[:, 1]))],
        heights_above_tray=heights,
    )
    if sampling is not None:
        cfg["sampling"].update(sampling)
    cfg["sampling"].pop("tray_min_ratio_by_height", None)
    points = motion_points_from_config(cfg, counts=counts)
    return cfg, points, Counter(point.height_index for point in points)
