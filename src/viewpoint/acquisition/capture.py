"""Capture rendering and dataset export.

``inspect_capture`` renders one pose and delegates the acceptance verdict to
``quality.assess``; ``save_capture`` writes the dataset files and the metadata
record. The QA thresholds themselves live in ``quality`` so they can be tested
without a simulator.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from PIL import Image, ImageDraw

from viewpoint.acquisition.quality import assess
from viewpoint.core.geometry import tray_ratio
from viewpoint.simulation.geometry import crop_box, cropped_intrinsics

if TYPE_CHECKING:
    from numpy.typing import NDArray

    from viewpoint.core.types import DepthArray, FloatArray, ImageArray, Record
    from viewpoint.simulation.world import World


def inspect_capture(world: World, T_BC: FloatArray) -> Record:
    """Render one capture, then hand the arrays to the quality assessment.

    Rendering is the only engine-dependent part; ``quality.assess`` is a pure
    function of the arrays, so the acceptance thresholds can be tested without a
    simulator.
    """
    rgb, z, body = world.render(T_BC)
    reference = world.isolated_food_masks(T_BC)
    report = assess(z, body, reference, world.food_ids, world.names, world.cfg)
    return {
        "rgb": rgb,
        "z": z.astype(np.float32),
        "depth_mm": report["depth_mm"],
        "labels": report["labels"],
        "metrics": report["metrics"],
        "failures": report["failures"],
    }


def _save_images(
    folder: Path, rgb: ImageArray, depth: DepthArray, labels: NDArray[np.uint16], prefix: str = ""
) -> None:
    for name, array in zip(("rgb", "depth_mm", "instance"), (rgb, depth, labels), strict=False):
        Image.fromarray(np.asarray(array)).save(folder / f"{prefix}{name}.png")
    Image.fromarray((labels > 0).astype(np.uint8) * 255).save(folder / f"{prefix}food_mask.png")


def save_capture(folder: Path, capture: Record, record: Record, geometry: Record, cfg: Record) -> Record:
    folder = Path(folder)
    folder.mkdir(parents=True)
    rgb, depth, labels = (capture[k] for k in ("rgb", "depth_mm", "labels"))
    _save_images(folder, rgb, depth, labels)
    np.save(folder / "depth_z_m.npy", capture["z"])

    food_uv, tray_uv = np.array(geometry["food_uv"]), np.array(geometry["tray_uv"])
    camera = cfg["camera"]["rgb"]
    postprocess = cfg["postprocess"]
    rect = None
    if postprocess["crop_mode"] == "tray_roi":
        proposed = crop_box(food_uv, tray_uv, camera, postprocess["crop_padding_px"])
        x0, y0, x1, y1 = proposed
        cropped_labels = labels[y0:y1, x0:x1]
        if not (0 <= x0 < x1 <= labels.shape[1] and 0 <= y0 < y1 <= labels.shape[0]):
            record["crop_error"] = "invalid_crop_bounds"
        elif np.count_nonzero(cropped_labels) != np.count_nonzero(labels):
            record["crop_error"] = "crop_would_remove_visible_food"
        else:
            _save_images(folder, rgb[y0:y1, x0:x1], depth[y0:y1, x0:x1], cropped_labels, prefix="crop_")
            rect = proposed

    overlay = Image.fromarray(rgb)
    d = ImageDraw.Draw(overlay)
    # Food ROI edges follow box_vertices' bit order: x/y/z bits 2/1/0.
    for i in range(8):
        for bit in (1, 2, 4):
            j = i ^ bit
            if i < j:
                d.line([tuple(food_uv[i]), tuple(food_uv[j])], fill=(40, 235, 175), width=2)
    d.line([tuple(v) for v in tray_uv] + [tuple(tray_uv[0])], fill=(255, 200, 60), width=2)
    if rect is not None:
        d.rectangle([x0, y0, x1 - 1, y1 - 1], outline=(80, 170, 255), width=2)
    overlay.save(folder / "overlay.png")
    record.update(
        geometry=geometry,
        quality=capture["metrics"],
        crop_mode=postprocess["crop_mode"],
        crop_bbox_xyxy=rect,
        crop_bbox_xywh=[x0, y0, x1 - x0, y1 - y0] if rect is not None else None,
        K_crop=cropped_intrinsics(camera, rect) if rect is not None else None,
        tray_ratio_cropped=tray_ratio(tray_uv, camera, rect) if rect is not None else None,
        label_definition="Visible surfaces; 0=background, IDs 1..N in config scene.foods order",
        depth_definition="Optical Z; PNG uint16 millimeters, 0 invalid; "
        "NPY geometric float32 meters before range masking",
    )
    (folder / "metadata.json").write_text(json.dumps(record, indent=2, ensure_ascii=False), encoding="utf-8")
    return record
