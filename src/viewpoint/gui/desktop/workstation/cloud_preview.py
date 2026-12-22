"""Live RealSense point-cloud preview and explicit PLY export."""

from __future__ import annotations

import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import TYPE_CHECKING

import numpy as np

from ...providers import service
from .cloud_view import CloudView
from .layout import button

if TYPE_CHECKING:
    from threading import Event

    from ...contracts import CloudScene, Robot

workstation = service("workstation")


class CloudPreview:
    def __init__(self, parent: tk.Tk, stop: Event, *, camera_frame: bool) -> None:
        self.stop = stop
        self.camera_frame = camera_frame
        self.pending_frames: deque[CloudScene] = deque(maxlen=1)
        self.saving = False
        self.window = tk.Toplevel(parent)
        self.window.title("RealSense point cloud")
        self.window.transient(parent)
        self.window.geometry("820x620")
        self.window.minsize(540, 400)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.window.bind("<Escape>", lambda _event: self.close())

        body = ttk.Frame(self.window, padding=12)
        body.pack(fill="both", expand=True)
        toolbar = ttk.Frame(body)
        toolbar.pack(fill="x", pady=(0, 8))
        self.save_button = button(toolbar, "Save point cloud", self.save, primary=True)
        self.save_button.state(["disabled"])
        button(toolbar, "Fit view", lambda: self.view.reset_view())
        button(toolbar, "Close", self.close)
        frame = "RGB optical frame" if camera_frame else "Workcell B"
        ttk.Label(toolbar, text=f"{frame} / mm", style="Muted.TLabel").pack(side="right")
        self.view = CloudView(body, lambda _region: None, self.show_error, empty_text="Waiting for valid depth points")
        self.view.pack(fill="both", expand=True)
        self.status = tk.StringVar(self.window, value="Opening RealSense")
        ttk.Label(body, textvariable=self.status).pack(fill="x", pady=(8, 0))
        self.update_job = self.window.after(80, self.update)

    def stream(self, driver: Robot | None, serial: str | None) -> Exception | None:
        """Run in the workstation worker and leave only the newest pending frame."""
        try:
            if self.stop.is_set():
                return None
            with workstation.open_cloud_preview(driver, serial) as capture:
                while not self.stop.is_set():
                    scene = capture()
                    if scene is not None:
                        self.pending_frames.append(scene)
                    self.stop.wait(0.20)
        except Exception as error:
            return error
        return None

    def update(self) -> None:
        if not self.saving and self.pending_frames:
            scene = self.pending_frames.popleft()
            if self.view.scene is None:
                self.view.load(scene)
                if self.camera_frame and self.view.projection is not None:
                    self.view._orbit().orientation[:] = np.diag([1, -1, -1])
                self.save_button.state(["!disabled"])
                self.status.set("Live preview")
            else:
                self.view.update_points(scene, max_display_points=60000)
            self.view.draw()
        self.update_job = self.window.after(80, self.update)

    def save(self) -> None:
        scene = self.view.scene
        if scene is None or self.saving:
            return
        self.saving = True
        try:
            path = filedialog.asksaveasfilename(
                parent=self.window,
                title="Save point cloud",
                defaultextension=".ply",
                initialfile="scene_rgb_optical.ply" if self.camera_frame else "scene_B.ply",
                filetypes=[("PLY point cloud", "*.ply")],
            )
            if path and self.window.winfo_exists():
                workstation.save_cloud_file(path, scene, camera_frame=self.camera_frame)
                self.status.set(f"Saved {Path(path).name}  /  {len(scene.xyz_mm):,} points")
        except (OSError, ValueError) as error:
            self.show_error(error)
        finally:
            self.saving = False

    def show_error(self, error: object) -> None:
        messagebox.showerror("RealSense point cloud", str(error), parent=self.window)

    def close(self) -> None:
        self.stop.set()
        if self.window.winfo_exists():
            self.window.after_cancel(self.update_job)
            self.window.destroy()
