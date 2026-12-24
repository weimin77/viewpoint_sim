"""Segment raised objects in a native D405 capture and project them to RGB."""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence
    from typing import Any

    from numpy.typing import NDArray

    from viewpoint.core.types import FloatArray, ImageArray, Record

DEFAULT_CONFIG = Path(__file__).with_name("config.json")


def load_config(path: str | Path = DEFAULT_CONFIG) -> Record:
    config = json.loads(Path(path).read_text(encoding="utf-8"))
    settings = config["segmentation"]
    lo, hi = settings["depth_range_mm"]
    if not 0 < lo < hi or config["streams"]["depth"]["depth_scale_m"] <= 0:
        raise ValueError("请检查 depth_range_mm 和 depth_scale_m")
    roi = settings.get("roi_xyxy")
    if roi is not None and (not isinstance(roi, list) or len(roi) != 4):
        raise ValueError("roi_xyxy 必须是四个像素坐标 [x0, y0, x1, y1]")
    return dict(config)


def _roi_bounds(roi_xyxy: Sequence[float] | None, width: int, height: int) -> tuple[int, int, int, int]:
    if roi_xyxy is None:
        return 0, 0, width, height
    values = np.asarray(roi_xyxy, dtype=np.float64)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError("ROI 必须是四个有限像素坐标 [x0, y0, x1, y1]")
    if not np.array_equal(values, np.floor(values)):
        raise ValueError("ROI 坐标必须是整数像素")
    x0, y0, x1, y1 = (int(value) for value in values)
    if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
        raise ValueError("ROI 必须是图像范围内的有效矩形")
    return x0, y0, x1, y1


def fit_plane(points: FloatArray) -> tuple[FloatArray, float]:
    """Return unit normal and positive offset in mm for the dominant support."""
    if len(points) < 100:
        raise ValueError("有效深度点不足，无法拟合支撑平面")
    rng = np.random.default_rng(3)
    samples = points[rng.integers(len(points), size=(600, 3))]
    normals = np.cross(samples[:, 1] - samples[:, 0], samples[:, 2] - samples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(lengths[:, None], 1e-9)
    offsets = (samples[:, 0] * normals).sum(axis=1)
    valid = (lengths > 1e-6) & (np.abs(normals[:, 2]) > 0.6)
    if not valid.any():
        raise ValueError("未找到朝向相机的支撑平面")
    normals, offsets = normals[valid], offsets[valid]
    subset = points[:: max(1, len(points) // 4000)]
    votes = (np.abs(subset @ normals.T - offsets) < 6).sum(axis=0)
    best = np.argmax(votes)
    normal, offset = normals[best], offsets[best]
    for _ in range(4):
        inliers = points[np.abs(points @ normal - offset) < 7]
        if len(inliers) < 0.2 * len(points):
            raise ValueError("平面内点不足，请检查深度范围和桌面可见面积")
        center = inliers.mean(axis=0)
        delta = inliers - center
        normal = np.linalg.eigh(delta.T @ delta)[1][:, 0]
        offset = center @ normal
    return normal * np.sign(offset), abs(offset)


def segment_depth(
    raw: NDArray[Any],
    camera: Record,
    height_mm: float | None = None,
    min_area_mm2: float | None = None,
    *,
    settings: Record | None = None,
    roi_xyxy: Sequence[float] | None = None,
) -> tuple[NDArray[Any], FloatArray]:
    if settings is None:
        settings = load_config()["segmentation"]
    if height_mm is None:
        height_mm = settings["height_mm"]
    if min_area_mm2 is None:
        min_area_mm2 = settings["min_area_mm2"]
    if height_mm <= 0 or not np.isfinite(min_area_mm2) or min_area_mm2 <= 0:
        raise ValueError("高度阈值和最小面积必须为正数")
    if raw.dtype != np.uint16 or raw.shape != (camera["height"], camera["width"]):
        raise ValueError("需要与深度内参匹配的原始 uint16 深度图")
    if np.any(camera.get("coeffs", [])):
        raise ValueError("仅支持已校正的深度流")
    height_low_mm = float(settings.get("height_low_mm", height_mm))
    if not np.isfinite(height_low_mm) or height_low_mm <= 0:
        raise ValueError("低高度阈值必须为正数")
    height_low_mm = min(height_low_mm, height_mm)
    grow_max_px = int(settings.get("grow_max_px", 0))
    if grow_max_px < 0:
        raise ValueError("grow_max_px 不能为负数")
    z = raw.astype(float) * (1000 * camera["depth_scale_m"])
    y, x = np.indices(z.shape)
    xyz = np.stack(((x - camera["ppx"]) * z / camera["fx"], (y - camera["ppy"]) * z / camera["fy"], z), axis=-1)
    lo, hi = settings["depth_range_mm"]
    valid = (raw != 65535) & (z >= lo) & (z <= hi)
    h, w = z.shape
    central = (abs(x - w / 2) < w / 3) & (abs(y - h / 2) < h * 0.45)
    normal, offset = fit_plane(xyz[central & valid])
    height = offset - xyz @ normal
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    seed = cv2.morphologyEx((valid & (height >= height_mm)).astype(np.uint8), cv2.MORPH_OPEN, kernel)
    mask: NDArray[Any]
    if height_low_mm < height_mm and grow_max_px > 0:
        # Hysteresis: keep low-threshold regions only near a strong seed region.
        candidate = cv2.morphologyEx((valid & (height >= height_low_mm)).astype(np.uint8), cv2.MORPH_OPEN, kernel)
        grow = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * grow_max_px + 1, 2 * grow_max_px + 1))
        mask = ((candidate > 0) & (cv2.dilate(seed, grow) > 0)).astype(np.uint8)
    else:
        mask = seed
    roi = settings.get("roi_xyxy") if roi_xyxy is None else roi_xyxy
    x0, y0, x1, y1 = _roi_bounds(roi, w, h)
    if not (x0 == 0 and y0 == 0 and x1 == w and y1 == h):
        region = np.zeros((h, w), dtype=bool)
        region[y0:y1, x0:x1] = True
        mask = (mask.astype(bool) & region).astype(np.uint8)
    count, components = cv2.connectedComponents(mask)
    labels = np.asarray(components, dtype=np.int32)
    # Local projected area parallel to the image plane, with z in millimetres.
    pixel_mm2 = z**2 / (camera["fx"] * camera["fy"])
    areas_mm2 = np.bincount(labels.ravel(), weights=pixel_mm2.ravel(), minlength=count)
    keep = np.flatnonzero(areas_mm2[1:] >= min_area_mm2) + 1
    # A tray rim forms an elongated strip running along the image boundary.
    # Check real frame edges only, not the artificial edges of a cropped ROI.
    border = np.concatenate((labels[0], labels[-1], labels[1:-1, 0], labels[1:-1, -1]))
    contacts = np.bincount(border, minlength=count)
    for component in keep[contacts[keep] > 0]:
        points = cv2.findNonZero((labels == component).astype(np.uint8))
        short, long = sorted(cv2.minAreaRect(points)[1])
        if long > 3 * short and contacts[component] >= 0.2 * long:
            keep = keep[keep != component]
    lookup = np.zeros(count, np.uint16)
    lookup[keep] = np.arange(1, len(keep) + 1)
    return lookup[labels], xyz


def color_pixels(points_mm: FloatArray, capture: Record) -> tuple[FloatArray, FloatArray, FloatArray]:
    """Project row vectors using the SDK column-major rotation in the calibration."""
    ext = capture["depth_to_color"]
    c = capture["streams"]["color"]
    points = points_mm @ np.asarray(ext["rotation"]) + 1000 * np.asarray(ext["translation_m"])
    x, y, z = points.T
    x, y = x / np.maximum(z, 1e-9), y / np.maximum(z, 1e-9)
    if np.any(c["coeffs"]):
        if c["model"].split(".")[-1] != "inverse_brown_conrady":
            raise ValueError("不支持该彩色相机畸变模型")
        # Match rs2_project_point_to_pixel for D405 model 2.
        k1, k2, p1, p2, k3 = c["coeffs"]
        r2 = x * x + y * y
        radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        x, y = x * radial, y * radial
        x, y = (x + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y + 2 * p2 * x * y + p1 * (r2 + 2 * y * y))
    return x * c["fx"] + c["ppx"], y * c["fy"] + c["ppy"], z


def project_labels(labels: NDArray[Any], xyz: FloatArray, capture: Record) -> NDArray[Any]:
    c = capture["streams"]["color"]
    result = np.zeros((c["height"], c["width"]), np.uint16)
    settings = capture.get("segmentation") or load_config()["segmentation"]
    lo, hi = settings["depth_range_mm"]
    valid = (xyz[..., 2] >= lo) & (xyz[..., 2] <= hi)
    u, v, z = color_pixels(xyz[valid], capture)
    u, v = np.rint(u).astype(int), np.rint(v).astype(int)
    inside = (z > 0) & (u >= 0) & (u < c["width"]) & (v >= 0) & (v < c["height"])
    # Keep the nearest surface, including background, for each RGB pixel.
    indices = np.flatnonzero(inside)
    order = indices[np.argsort(z[inside])]
    pixels, first = np.unique(v[order] * c["width"] + u[order], return_index=True)
    result.flat[pixels] = labels[valid][order[first]]
    # Forward projection can skip a row or column when focal lengths differ.
    # Only fill gaps with no depth sample, never overwrite observed background.
    missing = np.ones(result.shape, bool)
    missing.flat[pixels] = False
    kernel = np.ones((3, 3), np.uint8)
    closed = cv2.morphologyEx(result, cv2.MORPH_CLOSE, kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    result[missing] = closed[missing]
    return result


def _end_zone(mask: NDArray[Any], outer: NDArray[Any], limit: int) -> NDArray[Any]:
    """Extend the search along the long axis where thin ends can lose depth."""
    (cx, cy), (w, h), angle = cv2.minAreaRect(cv2.findNonZero(mask))
    if w < h:
        w, h, angle = h, w, angle + 90
    if h <= 0 or w < 1.6 * h or limit <= 20:
        return np.zeros_like(mask, dtype=bool)
    theta = np.deg2rad(angle)
    y, x = np.ogrid[: mask.shape[0], : mask.shape[1]]
    along = (x - cx) * np.cos(theta) + (y - cy) * np.sin(theta)
    across = -(x - cx) * np.sin(theta) + (y - cy) * np.cos(theta)
    zone = (abs(along) > 0.42 * w) & (abs(across) < 0.95 * h) & (outer < min(limit, round(w * 0.52)))
    return np.asarray(zone, dtype=bool)


def refine(bgr: ImageArray, projected: NDArray[Any], *, band_px: int = 160) -> NDArray[Any]:
    """Keep projected labels and add connected colour evidence near each instance."""
    if band_px < 0:
        raise ValueError("band_px 不能为负数")
    result = projected.copy()
    if not band_px or not projected.any():
        return result
    b, g, r = cv2.split(bgr.astype(np.float32))
    features = np.stack((128 + 4 * (r - b), 128 + 800 * (g - b) / (g + 10), g), axis=-1)
    features = np.clip(features, 0, 255).astype(np.uint8)
    # A weak prior for smooth, warm surfaces against cool, reflective surroundings.
    variance = cv2.blur(g * g, (7, 7)) - cv2.blur(g, (7, 7)) ** 2
    chroma = cv2.blur(r - b, (5, 5))
    smooth_warm = (variance < 15**2) & (r > b) & (g > b)
    best = np.full(projected.shape, np.inf)
    height, width = projected.shape
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    for label in np.unique(projected[projected > 0]):
        mask = (projected == label).astype(np.uint8)
        outer = cv2.distanceTransform(1 - mask, cv2.DIST_L2, 5)
        ends = _end_zone(mask, outer, band_px)
        search = ((outer <= min(20, band_px)) | ends) & (projected == 0)
        if search.sum() < 5 or mask.sum() < 5:
            continue
        seed = np.full(mask.shape, cv2.GC_BGD, dtype=np.uint8)
        seed[search] = cv2.GC_PR_BGD
        seed[search & ends & smooth_warm] = cv2.GC_PR_FGD
        seed[mask > 0] = cv2.GC_PR_FGD
        inner = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
        seed[inner > min(10, inner.max() * 0.65)] = cv2.GC_FGD
        # Include a ring of known background for fitting the colour models.
        x, y, w, h = cv2.boundingRect(seed)
        roi = np.s_[max(0, y - 16) : min(height, y + h + 16), max(0, x - 16) : min(width, x + w + 16)]
        if (seed[roi] == cv2.GC_BGD).sum() < 5:
            continue
        cv2.setRNGSeed(42)
        cv2.grabCut(
            features[roi], seed[roi], (0, 0, 0, 0), np.zeros((1, 65)), np.zeros((1, 65)), 3, cv2.GC_INIT_WITH_MASK
        )
        # Reject high-contrast reflections away from the measured silhouette.
        foreground = seed[roi] % 2
        foreground[(outer[roi] > 20) & (variance[roi] > 20**2)] = 0
        # Far from the measured edge require colour support when the local
        # background and the object have distinguishable colour temperatures.
        ring = (outer > 20) & (outer < 70) & (projected == 0)
        if ends.any() and ring.any():
            center = np.median(chroma[mask > 0])
            contrast = center - np.median(chroma[ring])
            if abs(contrast) > 10:
                unlike = (center - chroma[roi]) * np.sign(contrast) > max(8, abs(contrast) / 2)
                foreground[(outer[roi] > 20) & unlike] = 0
        # Test overlap before dilation so a thin bridge cannot attach debris.
        cleaned = cv2.erode(foreground, kernel)
        count, parts = cv2.connectedComponents(cleaned)
        overlap = np.bincount(parts[mask[roi] > 0], minlength=count)
        attached = overlap >= 0.05 * mask.sum()
        attached[0] = False
        connected = cv2.dilate(attached[parts].astype(np.uint8), kernel) > 0
        take = connected & search[roi] & (outer[roi] < best[roi])
        best[roi][take] = outer[roi][take]
        result[roi][take] = label
    return result


@dataclass
class SegmentationResult:
    """Binary masks are uint8 (0/255). Instance labels are uint16 (0 = background)."""

    depth_labels: NDArray[Any]
    rgb_labels: NDArray[Any]
    refined_labels: NDArray[Any]

    @property
    def depth_mask(self) -> ImageArray:
        return (self.depth_labels > 0).astype(np.uint8) * 255

    @property
    def rgb_mask(self) -> ImageArray:
        return (self.rgb_labels > 0).astype(np.uint8) * 255

    @property
    def refined_mask(self) -> ImageArray:
        return (self.refined_labels > 0).astype(np.uint8) * 255


def segment_food(
    depth: NDArray[Any],
    rgb: NDArray[Any],
    *,
    color_order: str = "RGB",
    config: str | Path | Record = DEFAULT_CONFIG,
    height_mm: float | None = None,
    min_area_mm2: float | None = None,
    roi_xyxy: Sequence[float] | None = None,
) -> SegmentationResult:
    """Segment a synchronized pair of raw Z16 and RGB8 arrays without saving files.

    min_area_mm2 filters depth components by projected area before RGB refinement.
    Use color_order="BGR" for OpenCV or a BGR8 camera stream. For repeated
    frames, config can be a dictionary returned by load_config().
    """
    capture = config if isinstance(config, dict) else load_config(config)
    if not isinstance(depth, np.ndarray) or not isinstance(rgb, np.ndarray):
        raise TypeError("depth 和 rgb 必须是 NumPy 图像数组")
    c = capture["streams"]["color"]
    if rgb.dtype != np.uint8 or rgb.shape != (c["height"], c["width"], 3):
        raise ValueError("需要与彩色内参匹配的三通道 uint8 图像")
    if color_order not in ("RGB", "BGR"):
        raise ValueError("color_order 必须是 RGB 或 BGR")
    labels, xyz = segment_depth(
        depth,
        capture["streams"]["depth"],
        height_mm,
        min_area_mm2,
        settings=capture["segmentation"],
        roi_xyxy=roi_xyxy,
    )
    projected = project_labels(labels, xyz, capture)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if color_order == "RGB" else rgb
    band = int(capture["segmentation"].get("refine_band_px", 160))
    return SegmentationResult(labels, projected, refine(np.asarray(bgr, dtype=np.uint8), projected, band_px=band))


def find_pair(folder: Path) -> tuple[Path, Path]:
    pairs = []
    for depth in sorted(folder.glob("depth*.png")):
        if depth.stem in ("depth", "depth_z16"):
            rgb = folder / "rgb.png"
        elif depth.stem.startswith("depth_") and not depth.stem.startswith("depth_aligned"):
            rgb = folder / ("rgb_" + depth.name[len("depth_") :])
        else:
            continue
        if rgb.is_file():
            pairs.append((depth, rgb))
    if not pairs:
        raise FileNotFoundError(f"{folder} 中未找到配对的原始深度图和 RGB 图")
    if len(pairs) > 1:
        raise ValueError("发现多组图像，请用 --depth 和 --rgb 指定一组")
    return pairs[0]


def run(
    folder: str | Path,
    output: str | Path,
    height_mm: float | None = None,
    min_area_mm2: float | None = None,
    *,
    config: str | Path = DEFAULT_CONFIG,
    depth: str | Path | None = None,
    rgb: str | Path | None = None,
    roi: Sequence[int] | None = None,
) -> None:
    if (depth is None) != (rgb is None):
        raise ValueError("--depth 和 --rgb 需要同时指定")
    if depth is None:
        depth, rgb = find_pair(Path(folder))
    raw = cv2.imread(str(depth), cv2.IMREAD_UNCHANGED)
    color = cv2.imread(str(rgb), cv2.IMREAD_COLOR)
    if raw is None or color is None:
        raise FileNotFoundError(f"无法读取图像 {depth} 或 {rgb}")
    result = segment_food(
        raw,
        color,
        color_order="BGR",
        config=config,
        height_mm=height_mm,
        min_area_mm2=min_area_mm2,
        roi_xyxy=roi,
    )
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)

    def save(name: str, image: NDArray[Any]) -> None:
        path = output / f"{name}.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(path)

    for name, ids, mask in (
        ("depth", result.depth_labels, result.depth_mask),
        ("rgb", result.rgb_labels, result.rgb_mask),
        ("refined", result.refined_labels, result.refined_mask),
    ):
        save(name + "_labels", ids)
        save(name + "_mask", mask)
        if name == "depth":
            continue
        save(name + "_cutout", np.dstack((color, mask)))
        overlay = color.copy()
        for label in np.unique(ids[ids > 0]):
            region = ids == label
            tint = [(30, 210, 255), (245, 100, 235), (100, 240, 60)][(int(label) - 1) % 3]
            overlay[region] = color[region] * 0.60 + np.array(tint) * 0.40
            contours, _ = cv2.findContours(region.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(overlay, contours, -1, tint, 1)
        save(name + "_overlay", overlay)
    print(f"{Path(depth).name} 深度实例数 {result.depth_labels.max()}，输出目录 {output}")


def main(argv: Sequence[str] | None = None) -> None:

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="D405 capture folder")
    parser.add_argument("--output", type=Path, default=Path("outputs") / "d405_masks")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--depth", type=Path, help="原始 uint16 深度图路径")
    parser.add_argument("--rgb", type=Path, help="原始彩色图路径")
    parser.add_argument("--height-mm", type=float)
    parser.add_argument("--min-area-mm2", type=float, help="最小连通域投影面积（mm²）")
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"), help="像素坐标 ROI 矩形")
    args = parser.parse_args(argv)
    run(**vars(args))


if __name__ == "__main__":
    main()
