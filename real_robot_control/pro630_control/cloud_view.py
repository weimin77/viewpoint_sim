"""Workcell point-cloud editor and orbitable camera-pose preview."""

from dataclasses import dataclass
import tkinter as tk
from tkinter import simpledialog

import numpy as np
from PIL import Image, ImageTk

from .cloud_geometry import (
    MIN_Z_SPAN_MM, OrbitView, OrthographicView, box_handles, estimate_food_height,
    rectangle_corners, resize_bounds,
)


FOOD_COLOR = "#F7BE77"
TRAY_COLOR = "#63DEB4"
HANDLE_RADIUS = 5


def pose_frustums(points, intrinsics, length_mm=55):
    """Return camera centers and four image-plane corners in workcell millimeters."""
    k = intrinsics
    pixels = np.array([[0, 0], [k["width"] - 1, 0],
                       [k["width"] - 1, k["height"] - 1], [0, k["height"] - 1]])
    rays = (pixels - [k["cx"], k["cy"]]) / [k["fx"], k["fy"]]
    local = np.vstack([np.zeros(3), np.column_stack((rays, np.ones(4))) * length_mm])
    transforms = np.array([p.candidate.T_BC_target for p in points], dtype=float).reshape(-1, 4, 4)
    return local @ transforms[:, :3, :3].transpose(0, 2, 1) + transforms[:, None, :3, 3] * 1000


@dataclass(frozen=True)
class Handle:
    region: str
    index: tuple | int | None
    xyz: np.ndarray


class CloudView(tk.Canvas):
    def __init__(self, parent, changed, error):
        super().__init__(parent, bg="#080E17", highlightthickness=0, height=470)
        self.changed = changed
        self.error = error
        self.scene = None
        self.axis = 1
        self.views = {}
        self.mode = "food"
        self.drawing_box = False
        self.notice = ""
        self.food = self.tray = self.tray_z = None
        self.food_z_confirmed = False
        self.food_z_manual = False
        self.height_label_bounds = {}
        self.frustums = np.empty((0, 5, 3))
        self.selected_pose = None
        self.start = self.pan_start = self.handle_drag = None
        self.preview_end = None
        self.pending_draw = None
        self.cloud_dirty = True
        self.photo = None
        self.bind("<Configure>", self.resized)
        self.bind("<ButtonPress-1>", self.press)
        self.bind("<B1-Motion>", self.drag)
        self.bind("<ButtonRelease-1>", self.release)
        self.bind("<Double-Button-1>", self.edit_height_value)
        self.bind("<ButtonPress-3>", self.start_pan)
        self.bind("<B3-Motion>", self.pan)
        self.bind("<ButtonRelease-3>", self.end_pan)
        self.bind("<MouseWheel>", self.mousewheel)
        self.bind("<Button-4>", lambda event: self.zoom(event, 1))
        self.bind("<Button-5>", lambda event: self.zoom(event, -1))
        self.bind("<Home>", lambda _event: self.reset_view())

    @property
    def projection(self):
        return self.views.get(self.axis)

    def size(self):
        return self.winfo_width(), self.winfo_height()

    def load(self, scene):
        self.scene = scene
        self.axis = None
        self.views.clear()
        self.food = self.tray = self.tray_z = None
        self.food_z_confirmed = False
        self.food_z_manual = False
        self.frustums = np.empty((0, 5, 3))
        self.selected_pose = None
        self.start = self.pan_start = self.handle_drag = None
        self.preview_end = None
        self.mode = "food"
        self.drawing_box = False
        self.notice = ""
        self.configure(cursor="")
        self.bounds = np.percentile(scene.xyz_mm, [1, 99], axis=0)
        stride = max(1, (len(scene.xyz_mm) + 179999) // 180000)
        self.display_xyz = scene.xyz_mm[::stride]
        self.display_colors = scene.colors[::stride]
        self.cloud_dirty = True
        self.resized()

    def resized(self, _event=None):
        self.cloud_dirty = True
        if self.projection is None:
            self.reset_view()
        else:
            self.schedule_draw()

    def tool(self, mode, *, new_box=False):
        self.mode = mode
        self.drawing_box = new_box
        self.start = self.handle_drag = self.preview_end = None
        self.notice = f"Drag an area to draw the {mode} box." if new_box else ""
        self.configure(cursor="crosshair" if new_box else "")
        self.draw()

    def clear(self):
        self.scene = self.photo = self.display_xyz = self.display_colors = None
        self.food = self.tray = self.tray_z = None
        self.food_z_confirmed = self.drawing_box = False
        self.food_z_manual = False
        self.notice = ""
        self.views.clear()
        self.start = self.pan_start = self.handle_drag = self.preview_end = None
        self.configure(cursor="")
        self.draw()

    def view(self, axis):
        if self.axis != axis:
            self.axis = axis
            self.start = self.handle_drag = self.preview_end = None
            self.drawing_box = False
            self.notice = ""
            self.configure(cursor="")
            self.cloud_dirty = True
            self.resized()

    def reset_view(self):
        size = self.size()
        if self.scene is None or min(size) < 2:
            self.draw()
            return
        low, high = self.bounds
        if self.axis is None:
            if len(self.frustums):
                all_poses = self.frustums.reshape(-1, 3)
                low = np.minimum(low, all_poses.min(axis=0))
                high = np.maximum(high, all_poses.max(axis=0))
            previous = self.projection
            orientation = None if previous is None else previous.orientation
            self.views[None] = OrbitView.fit(low, high, size, orientation=orientation)
        else:
            self.views[self.axis] = OrthographicView.fit(self.axis, low, high, size)
        self.cloud_dirty = True
        self.schedule_draw()

    def set_poses(self, points, intrinsics):
        self.frustums = pose_frustums(points, intrinsics)
        self.selected_pose = None
        if self.axis is None:
            self.reset_view()
        else:
            self.views.pop(None, None)
            self.draw()

    def clear_poses(self):
        if len(self.frustums):
            self.frustums = np.empty((0, 5, 3))
            self.selected_pose = None
            self.draw()

    def highlight(self, index):
        self.selected_pose = index if index is not None and index < len(self.frustums) else None
        self.draw()

    def schedule_draw(self):
        if self.pending_draw is None:
            self.pending_draw = self.after(16, self.finish_draw)

    def finish_draw(self):
        self.pending_draw = None
        self.draw()

    def pixels(self, xyz):
        return self.projection.project(np.asarray(xyz), self.size())[0]

    def plane_xyz(self, coordinates):
        xyz = np.zeros((len(coordinates), 3))
        xyz[:, [0, self.axis]] = coordinates
        return xyz

    def cloud_image(self, size):
        width, height = size
        projected, depth = self.projection.project(self.display_xyz, size)
        nearby = ((projected >= -2) & (projected < np.array(size) + 2)).all(axis=1)
        order = np.flatnonzero(nearby)
        order = order[np.argsort(-depth[order], kind="stable")]
        x, y = np.rint(projected[order]).astype(int).T
        ranks = np.arange(len(order), dtype=np.int32)
        buffer = np.full(width * height, -1, dtype=np.int32)
        zoom = self.projection.magnification
        radius = 2 if zoom >= 4 else 1 if zoom >= 1.15 or len(self.display_xyz) < 2000 else 0
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx*dx + dy*dy > radius*radius:
                    continue
                px, py = x + dx, y + dy
                keep = (px >= 0) & (py >= 0) & (px < width) & (py < height)
                np.maximum.at(buffer, py[keep] * width + px[keep], ranks[keep])
        raster = np.full((height * width, 3), (8, 14, 23), dtype=np.uint8)
        visible = buffer >= 0
        raster[visible] = self.display_colors[order[buffer[visible]]]
        return Image.fromarray(raster.reshape(height, width, 3))

    def draw(self, _event=None):
        self.delete("all")
        self.height_label_bounds.clear()
        width, height = self.size()
        if self.scene is None or self.projection is None:
            self.create_text(width / 2, height / 2, text="Import or capture a scene to edit regions",
                             font="TkDefaultFont", fill="#EAF2FB")
            return
        if self.cloud_dirty:
            self.photo = ImageTk.PhotoImage(self.cloud_image((width, height)), master=self)
            self.cloud_dirty = False
        self.create_image(0, 0, anchor="nw", image=self.photo)
        self.draw_regions()
        self.draw_poses()
        self.draw_handles()
        self.draw_selection()
        label = {1: "Top  ·  X / Y", 2: "Side  ·  X / Z",
                 None: "3D  ·  Drag to orbit"}[self.axis]
        count = len(self.frustums)
        caption = f"{label}   /   mm"
        if count:
            caption += f"   ·   {count} {'pose' if count == 1 else 'poses'}"
        self.draw_caption(16, 14, caption, anchor="nw")
        notice = self.notice
        if not notice and self.food is not None and not self.food_z_confirmed:
            notice = "Food height needs confirmation. Adjust Top Z or Bottom Z in 3D or Side XZ."
        if notice:
            self.draw_caption(16, height - 14, notice, anchor="sw", wrap=width - 32)

    def draw_caption(self, x, y, text, *, anchor, wrap=0):
        caption = self.create_text(x, y, anchor=anchor, text=text, width=max(wrap, 0),
                                   font="TkDefaultFont", fill="#FFFFFF")
        x0, y0, x1, y1 = self.bbox(caption)
        bounds = x0 - 6, y0 - 4, x1 + 6, y1 + 4
        backing = self.create_rectangle(*bounds, fill="#101927", outline="#546884")
        self.tag_lower(backing, caption)
        return bounds

    def draw_polyline(self, xy, color, *, close=False, width=2, **style):
        if np.isfinite(xy).all():
            if close:
                xy = np.vstack([xy, xy[0]])
            self.create_line(*xy.ravel(), fill=color, width=width, **style)

    def draw_regions(self):
        if self.axis is None:
            self.draw_regions_3d()
            return
        if self.food is not None:
            corners = rectangle_corners(self.food[:, [0, self.axis]])
            width = 3 if self.mode == "food" and not self.drawing_box else 2
            self.draw_polyline(self.pixels(self.plane_xyz(corners)), FOOD_COLOR, close=True, width=width)
        if self.axis == 1:
            if self.tray is not None:
                width = 3 if self.mode == "tray" and not self.drawing_box else 2
                self.draw_polyline(self.pixels(self.plane_xyz(self.tray)), TRAY_COLOR, close=True, width=width)
        elif self.tray_z is not None:
            y = self.pixels([[0, 0, self.tray_z]])[0, 1]
            self.create_line(0, y, self.winfo_width(), y, fill=TRAY_COLOR, dash=(4, 4))

    def draw_regions_3d(self):
        if self.food is not None:
            xy = rectangle_corners(self.food[:, :2])
            rings = [self.pixels(np.column_stack((xy, [z] * 4))) for z in self.food[:, 2]]
            for ring in rings:
                self.draw_polyline(ring, FOOD_COLOR, close=True)
            for lower, upper in zip(*rings):
                self.draw_polyline(np.stack([lower, upper]), FOOD_COLOR)
        if self.tray is not None and self.tray_z is not None:
            corners = np.column_stack((self.tray, [self.tray_z] * 4))
            self.draw_polyline(self.pixels(corners), TRAY_COLOR, close=True)

    def draw_poses(self):
        for index, pose in enumerate(self.frustums):
            dots = self.pixels(pose)
            center, corners = dots[0], dots[1:]
            if not np.isfinite(center).all():
                continue
            selected = index == self.selected_pose
            color = "#FFF19C" if selected else "#82AAFF"
            weight = 3 if selected else 1
            if self.axis is None:
                self.draw_polyline(corners, color, close=True, width=weight)
                for corner in corners:
                    self.draw_polyline(np.stack([center, corner]), color, width=weight)
            else:
                self.draw_polyline(np.stack([center, corners.mean(axis=0)]),
                                   color, width=weight, arrow="last")
            x, y = center
            self.create_oval(x-3, y-3, x+3, y+3, fill=color, outline="#151F2E")

    def handles(self):
        if self.axis is None:
            if self.food is not None:
                x, y = self.food[:, :2].mean(axis=0)
                for index, z in enumerate(self.food[:, 2]):
                    yield Handle("food_z", index, np.array([x, y, z]))
            return
        if self.food is not None:
            for index, xy in box_handles(self.food[:, [0, self.axis]]):
                yield Handle("food", index, self.plane_xyz([xy])[0])
        if self.axis == 1 and self.tray is not None:
            bounds = np.stack([self.tray.min(axis=0), self.tray.max(axis=0)])
            for index, xy in box_handles(bounds):
                yield Handle("tray", index, self.plane_xyz([xy])[0])
        if self.axis == 2 and self.tray_z is not None:
            x = self.tray[:, 0].mean() if self.tray is not None else self.projection.center[0]
            yield Handle("tray_z", None, np.array([x, 0., self.tray_z]))

    def projected_handles(self):
        handles = list(self.handles())
        if not handles:
            return
        pixels = self.pixels([handle.xyz for handle in handles])
        if self.axis is None and np.isfinite(pixels).all():
            direction = pixels[1] - pixels[0]
            perpendicular = np.array([direction[1], -direction[0]])
            length = np.linalg.norm(perpendicular)
            offset = perpendicular * (13 / length) if length > 1 else np.array([13., 0.])
            if offset[0] < 0:
                offset *= -1
            pixels += np.stack([-offset, offset])
        for handle, pixel in zip(handles, pixels):
            if np.isfinite(pixel).all():
                yield handle, pixel

    def draw_handles(self):
        size = HANDLE_RADIUS
        if self.drawing_box:
            return
        for handle, pixel in self.projected_handles():
            x, y = pixel
            color = FOOD_COLOR if handle.region in ("food", "food_z") else TRAY_COLOR
            moves_region = handle.index in ((0, 0), None)
            shape = self.create_oval if moves_region else self.create_rectangle
            shape(x-size, y-size, x+size, y+size, fill=color, outline="#111C2A", width=2)
            if handle.region == "food_z":
                top = handle.index == 1
                self.draw_polyline(np.stack([self.pixels([handle.xyz])[0], pixel]), color, width=1)
                label = "Top Z" if top else "Bottom Z"
                self.height_label_bounds[handle.index] = self.draw_caption(
                    x + (14 if top else -14), y, f"{label}  {handle.xyz[2]:.3f} mm",
                    anchor="w" if top else "e",
                )

    def draw_selection(self):
        if self.start is not None and self.preview_end is not None:
            self.create_rectangle(*self.start, *self.preview_end, outline="#EAF2FB", tags="selection")

    def hit_handle(self, pixel):
        preferred = {"food": "food", "tray": "tray", "height": "tray_z"}.get(self.mode)
        candidates = []
        for handle, position in self.projected_handles():
            distance = np.linalg.norm(position - pixel)
            if distance <= HANDLE_RADIUS + (7 if handle.region == "food_z" else 4):
                candidates.append((distance + (0 if handle.region == preferred else 2), handle))
            elif handle.region == "food_z":
                bounds = self.height_label_bounds.get(handle.index)
                x, y = pixel
                if bounds and bounds[0] <= x <= bounds[2] and bounds[1] <= y <= bounds[3]:
                    candidates.append((distance, handle))
        if candidates:
            return min(candidates, key=lambda entry: entry[0])[1]
        return None

    def top_region_at(self, pixel):
        candidates = []
        for name, corners in (("food", None if self.food is None else self.food[:, :2]),
                              ("tray", self.tray)):
            if corners is None:
                continue
            points = self.pixels(self.plane_xyz(corners))
            low, high = points.min(axis=0), points.max(axis=0)
            padding = HANDLE_RADIUS
            if np.any(pixel < low - padding) or np.any(pixel > high + padding):
                continue
            edge = min(np.abs(pixel - low).min(), np.abs(pixel - high).min())
            area = np.prod(high - low)
            score = (0, edge) if edge <= padding else (1, area)
            candidates.append(((*score, name != self.mode), name))
        return min(candidates)[1] if candidates else None

    def press(self, event):
        if self.scene is None or self.projection is None:
            return
        self.focus_set()
        self.start = event.x, event.y
        handle = None if self.drawing_box else self.hit_handle(self.start)
        if self.axis == 2 and self.mode == "height" and handle is not None and handle.region != "tray_z":
            handle = None
        if handle is not None:
            self.handle_drag = handle, self.region_snapshot(handle.region)
            if handle.region == "food_z":
                self.configure(cursor="sb_v_double_arrow")
        if self.axis == 1 and not self.drawing_box:
            region = handle.region if handle is not None else self.top_region_at(np.asarray(self.start))
            if region is not None:
                self.mode = region
                self.schedule_draw()

    def edit_height_value(self, event):
        if self.scene is None or self.axis is not None or self.projection is None:
            return
        handle = self.hit_handle((event.x, event.y))
        if handle is None or handle.region != "food_z":
            return
        self.start = self.handle_drag = None
        self.configure(cursor="")
        index = handle.index
        bounds = self.food[:, 2].copy()
        value = simpledialog.askfloat(
            "Food ROI height",
            "Top Z (mm)" if index else "Bottom Z (mm)",
            initialvalue=float(bounds[index]), parent=self,
        )
        if value is not None and np.isfinite(value):
            if (index == 0 and value >= bounds[1]) or (index == 1 and value <= bounds[0]):
                self.error("Bottom Z must be lower than Top Z")
            else:
                self.food[index, 2] = value
                self.food_z_confirmed = self.food_z_manual = True
                self.changed("food")
                self.draw()
        return "break"

    def region_snapshot(self, region):
        value = getattr(self, "food" if region == "food_z" else region)
        return value.copy() if isinstance(value, np.ndarray) else value

    def drag_handle(self, pixel):
        handle, initial = self.handle_drag
        if handle.region == "food_z":
            delta = np.asarray(pixel) - self.start
            z = handle.xyz[2] + self.projection.vertical_drag(handle.xyz, delta, self.size())
            low, high = initial[:, 2]
            span = min(MIN_Z_SPAN_MM, high - low)
            self.food[handle.index, 2] = min(z, high - span) if handle.index == 0 else max(z, low + span)
            return
        start = self.projection.plane_at(self.start, self.size())
        delta = self.projection.plane_at(pixel, self.size()) - start
        if handle.region == "food":
            axes = [0, self.axis]
            self.food[:, axes] = resize_bounds(initial[:, axes], handle.index, delta)
        elif handle.region == "tray_z":
            self.tray_z = initial + delta[1]
        elif handle.region == "tray":
            bounds = np.stack([initial.min(axis=0), initial.max(axis=0)])
            self.tray = rectangle_corners(resize_bounds(bounds, handle.index, delta))

    def drag(self, event):
        if self.start is None:
            return
        pixel = event.x, event.y
        if self.handle_drag is not None:
            self.drag_handle(pixel)
            self.schedule_draw()
        elif self.axis is None:
            self.projection.rotate(np.asarray(pixel) - self.start)
            self.start = pixel
            self.cloud_dirty = True
            self.schedule_draw()
        elif self.drawing_box:
            self.preview_end = pixel
            self.delete("selection")
            self.draw_selection()

    def release(self, event):
        if self.start is None:
            return
        start = self.start
        pixel = event.x, event.y
        region = None
        if self.handle_drag is not None:
            handle, initial = self.handle_drag
            self.drag_handle(pixel)
            if not np.array_equal(self.region_snapshot(handle.region), initial):
                region = handle.region
                if region == "food_z" or (region == "food" and self.axis == 2
                                         and not np.array_equal(self.food[:, 2], initial[:, 2])):
                    self.food_z_confirmed = self.food_z_manual = True
                    region = "food"
        elif self.drawing_box or (self.axis == 2 and self.mode == "height"):
            region = self.create_region(start, pixel)
        elif self.axis is None and pixel != start:
            self.projection.rotate(np.asarray(pixel) - start)
            self.cloud_dirty = True
        self.start = self.handle_drag = self.preview_end = None
        self.delete("selection")
        if self.axis is None:
            self.configure(cursor="")
        if region is not None:
            self.drawing_box = False
            self.notice = ""
            self.configure(cursor="")
            self.changed(region)
        self.schedule_draw()

    def create_region(self, start, pixel):
        end = self.projection.plane_at(pixel, self.size())
        if self.mode == "height" and self.axis == 2:
            self.tray_z = float(end[1])
            return "tray_z"
        if self.mode not in ("food", "tray"):
            return None
        first = self.projection.plane_at(start, self.size())
        low, high = np.minimum(first, end), np.maximum(first, end)
        if np.any(np.abs(np.asarray(pixel) - start) < 3):
            if self.drawing_box:
                self.notice = "Drag a box at least 3 pixels wide and tall."
            return None
        if self.mode == "tray":
            self.tray = rectangle_corners(np.array([low, high]))
            return "tray"
        self.food_z_manual = False
        self.food = np.column_stack(([low, high], self.bounds[:, 2]))
        self.estimate_food_z()
        return "food"

    def set_tray_height(self, height):
        self.tray_z = height
        if height is not None and self.food is not None and not self.food_z_manual:
            self.estimate_food_z()

    def estimate_food_z(self):
        xyz = self.scene.xyz_mm
        top = self.views.get(1)
        pixel_margin = 0. if top is None else .5 / top.scale
        low, high = self.food[:, :2]
        inside = ((xyz[:, :2] >= low - pixel_margin) & (xyz[:, :2] <= high + pixel_margin)).all(axis=1)
        estimate = estimate_food_height(xyz[inside, 2], self.tray_z)
        self.food_z_confirmed = estimate is not None
        if estimate is None:
            low, high = self.bounds[:, 2]
            span = max(MIN_Z_SPAN_MM, min(1., .1 * (high - low)))
            estimate = (low, high) if self.tray_z is None else (self.tray_z, self.tray_z + span)
        self.food[:, 2] = estimate[0], max(estimate[1], estimate[0] + MIN_Z_SPAN_MM)

    def start_pan(self, event):
        if self.scene is not None and self.projection is not None:
            self.pan_start = event.x, event.y

    def pan(self, event):
        if self.pan_start is None:
            return
        pixel = event.x, event.y
        self.projection.pan(np.asarray(pixel) - self.pan_start, self.size())
        self.pan_start = pixel
        self.cloud_dirty = True
        self.schedule_draw()

    def end_pan(self, _event):
        self.pan_start = None

    def mousewheel(self, event):
        if event.delta:
            steps = event.delta / 120 if abs(event.delta) >= 120 else np.sign(event.delta)
            self.zoom(event, steps)

    def zoom(self, event, steps):
        if self.projection is not None:
            self.projection.zoom((event.x, event.y), 1.2 ** np.clip(steps, -5, 5), self.size())
            self.cloud_dirty = True
            self.schedule_draw()
