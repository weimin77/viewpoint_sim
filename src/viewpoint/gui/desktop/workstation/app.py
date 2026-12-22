"""Physical myCobot Pro 630 and RealSense acquisition desktop."""

from __future__ import annotations

import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event
from tkinter import filedialog, messagebox, ttk
from tkinter import font as tkfont
from typing import TYPE_CHECKING

import numpy as np
from PIL import Image

from ...providers import service
from .. import widgets as sim_ui
from .cloud_preview import CloudPreview
from .layout import build_layout, button, field, form_row, note, section

if TYPE_CHECKING:
    from collections.abc import Callable
    from concurrent.futures import Future
    from contextlib import AbstractContextManager
    from typing import Any

    import numpy as np
    from numpy.typing import NDArray

    from ...contracts import CloudScene, Point, Robot, SimulationWorld
    from .cloud_view import CloudView

    FloatArray = NDArray[np.float64]
    Record = dict[str, Any]

workstation = service("workstation")


MATRIX_FILES = [("Matrix", ("*.json", "*.txt", "*.csv"))]


def _open_robot(settings: object) -> tuple[AbstractContextManager[Robot], Robot, FloatArray]:
    connection = workstation.connect_robot(settings)
    robot = connection.__enter__()
    try:
        joints = robot.read_joints()
    except BaseException:
        connection.__exit__(None, None, None)
        raise
    return connection, robot, joints


def _select(book: ttk.Notebook, tab: tk.Misc | str | None = None) -> str:
    # Tk returns the selected widget path when called without a tab.
    select: Callable[..., str] = book.select
    return select() if tab is None else select(tab)


class Workstation:
    body: ttk.Panedwindow
    scene_step: str
    model_view: sim_ui.SceneViewport
    camera_view: sim_ui.CameraPreview
    cloud: CloudView
    targets: tk.Listbox
    save_button: ttk.Button
    steps: ttk.Notebook
    views: ttk.Notebook
    robot_tab: ttk.Frame
    cloud_tab: ttk.Frame
    image_tab: ttk.Frame
    host_entry: ttk.Entry
    speed_entry: ttk.Entry
    axes_entry: ttk.Entry
    link_button: ttk.Button
    robot_details_button: ttk.Button
    capture_cloud_button: ttk.Button
    pick_tray_button: ttk.Button
    tray_height_entry: ttk.Entry
    layers: ttk.Frame
    run_button: ttk.Button
    stop_button: ttk.Button
    future: Future[Any] | None
    feedback: Future[FloatArray] | None
    done: Callable[[Any], object] | None
    connection: AbstractContextManager[Robot] | None
    robot: Robot | None
    world: SimulationWorld | None
    plan: tuple[Record, list[Point], list[int]] | None
    sampling_window: tk.Toplevel | None
    motion_controls: list[ttk.Button]
    layer_rows: list[tuple[ttk.Frame, tk.StringVar, tk.StringVar]]
    events: SimpleQueue[tuple[str, Any]]

    DEFAULT_FONT_SIZE = 13

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("Viewpoint Workstation")
        root.minsize(960, 660)
        width = max(960, min(1320, root.winfo_screenwidth() - 48))
        height = max(660, min(840, root.winfo_screenheight() - 80))
        root.geometry(f"{width}x{height}")
        self.font_size = self.DEFAULT_FONT_SIZE
        self.set_fonts()
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="workcell")
        self.events = SimpleQueue()
        self.cancel = Event()
        self.future = self.done = None
        self.feedback = None
        self.connection = self.robot = self.world = self.plan = None
        self.sampling_window = None
        planning = workstation.read_planning_config()
        preferences = workstation.read_preferences(planning)
        self.cloud_transform = preferences["cloud_transform"]
        self.initial_layers = preferences["layers"]
        self.closing = False
        self.layer_rows = []
        self.motion_controls = []
        self.status = tk.StringVar(value="Offline")
        self.plan_status = tk.StringVar(value="Load a scene and select both regions.")
        self.config = preferences["robot_path"]
        try:
            self.robot_config = workstation.read_robot_config(self.config)
        except FileNotFoundError:
            self.config = str(workstation.ROBOT_PATH)
            self.robot_config = workstation.read_robot_config(self.config)
            self.status.set("Saved robot settings file missing. Loaded the default file.")
        self.host, self.speed, self.axes = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self.robot_options = {key: tk.StringVar() for key in workstation.ROBOT_ADVANCED_FIELDS}
        self.fill_robot_fields()
        self.serial = tk.StringVar(value=preferences["serial"])
        self.tcp = tk.StringVar()
        self.matrix_unit = tk.StringVar(value=preferences["matrix_unit"])
        self.cloud_unit = tk.StringVar(value=preferences["cloud_unit"])
        self.scene_size = tk.StringVar()
        camera = planning["camera"]
        rgb = camera.get("rgb", {})
        self.intrinsics = {key: tk.StringVar(value=str(rgb.get(key, ""))) for key in workstation.INTRINSICS_KEYS}
        depth_range = camera.get("depth_range", camera.get("depth_range_mm"))
        if depth_range is None:
            depth_range = 1000 * np.asarray(camera.get("depth_range_m", (0.07, 0.5)))
        self.depth_limits = [tk.StringVar(value=str(limit)) for limit in depth_range]
        self.sampling_fields = {}
        for key in workstation.SAMPLING_FIELDS:
            value = preferences["sampling"].get(key, "")
            text = " ".join(map(str, value)) if isinstance(value, list) else str(value)
            self.sampling_fields[key] = tk.StringVar(value=text)
        self.tray_z = tk.StringVar()
        self.output = tk.StringVar(value=preferences["output"])
        build_layout(self)
        self.steps.bind("<<NotebookTabChanged>>", self.scene_tab_changed)
        for key in ("plus", "equal", "minus", "0"):
            root.bind(f"<Control-{key}>", self.resize_text)
        self.serial.trace_add("write", lambda *_: self._camera_changed())
        self.tray_z.trace_add("write", self.tray_height_changed)
        for variable in (*self.sampling_fields.values(), *self.depth_limits, *self.intrinsics.values()):
            variable.trace_add("write", lambda *_: self._invalidate())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh()
        root.after(40, self.tick)
        root.after(600, self.poll_feedback)

    def set_fonts(self) -> None:
        family = sim_ui._configure_theme(self.root, ttk, font_size=self.font_size)
        tkfont.nametofont("TkDefaultFont", root=self.root).configure(family=family, size=self.font_size)
        tkfont.nametofont("TkTextFont", root=self.root).configure(family=family, size=self.font_size)
        tkfont.nametofont("TkFixedFont", root=self.root).configure(size=self.font_size)

    def resize_text(self, event: tk.Event[tk.Misc]) -> str:
        if event.keysym == "0":
            self.font_size = self.DEFAULT_FONT_SIZE
        else:
            step = -1 if event.keysym == "minus" else 1
            self.font_size = max(11, min(17, self.font_size + step))
        self.set_fonts()
        sash: Callable[[int, int], object] = self.body.sashpos
        sash(0, 490 + 20 * (self.font_size - self.DEFAULT_FONT_SIZE))
        self.cloud.draw()
        return "break"

    def add_layer(self, height: float = 450, count: int = 8) -> None:
        row = form_row(self.layers)
        values = tk.StringVar(value=str(height)), tk.StringVar(value=str(count))
        self.layer_rows.append((row, *values))
        for value in values:
            ttk.Entry(row, textvariable=value, width=12, style="Studio.TEntry").pack(side="left", padx=(0, 8))
            value.trace_add("write", lambda *_: self._invalidate())
        self._invalidate()

    def remove_layer(self) -> None:
        if len(self.layer_rows) > 1:
            self.layer_rows.pop()[0].destroy()
            self._invalidate()

    def error(self, error: object) -> None:
        self.status.set(str(error))
        details = "\n".join([str(error), *getattr(error, "__notes__", ())])
        messagebox.showerror("Viewpoint Workstation", details, parent=self.root)

    def worker(self, task: Callable[[], Any], done: Callable[[Any], object] | None, text: str) -> None:
        if self.future is not None or self.closing:
            return
        self.cancel.clear()
        self.status.set(text)
        self.future = self.executor.submit(task)
        self.done = done
        self.refresh()

    def tick(self) -> None:
        try:
            while True:
                event, value = self.events.get_nowait()
                if event == "joints":
                    self.show_joints(value)
                elif event == "image":
                    self.show_image(value)
        except Empty:
            pass
        if self.feedback is not None and self.feedback.done():
            feedback, self.feedback = self.feedback, None
            try:
                if not self.closing and self.robot is not None and self.future is None:
                    self.show_joints(feedback.result())
            except Exception as error:
                self.status.set(f"Feedback lost: {error}")
        if self.future is not None and self.future.done():
            future, done = self.future, self.done
            self.future = self.done = None
            try:
                result = future.result()
                if done is not None:
                    done(result)
            except InterruptedError as error:
                if any(note.startswith("Could not confirm task_stop") for note in getattr(error, "__notes__", ())):
                    self.error(error)
                else:
                    self.status.set(str(error))
            except Exception as error:
                self.error(error)
            self.refresh()
        if self.closing and self.future is None and self.feedback is None:
            self.finish_close()
            return
        self.root.after(40, self.tick)

    def refresh(self) -> None:
        connected = self.robot is not None
        idle = self.future is None
        self.link_button.configure(
            text="Disconnect" if connected else "Connect", state="normal" if idle else "disabled"
        )
        self.save_button.configure(state="normal" if idle else "disabled")
        self.capture_cloud_button.configure(state="normal" if idle else "disabled")
        for widget in (self.host_entry, self.speed_entry, self.axes_entry, self.robot_details_button):
            widget.configure(state="normal" if idle and not connected else "disabled")
        for control in self.motion_controls:
            control.configure(state="normal" if idle and connected else "disabled")
        self.run_button.configure(state="normal" if idle and connected and self.plan else "disabled")
        self.stop_button.configure(state="normal" if not idle else "disabled")

    def _dialog_parent(self) -> tk.Misc | None:
        current: Callable[[], tk.Misc | None] = self.root.grab_current
        return current()

    def choose_config(self) -> None:
        path = filedialog.askopenfilename(parent=self._dialog_parent() or self.root, filetypes=[("JSON", "*.json")])
        if path:
            try:
                config = workstation.read_robot_config(path)
            except (OSError, ValueError) as error:
                self.error(error)
                return
            self.config = path
            self.robot_config = config
            self.fill_robot_fields()
            self.status.set(f"Loaded robot settings  /  {Path(path).name}")

    def fill_robot_fields(self) -> None:
        fields = {"host": self.host, "speed": self.speed, "axes": self.axes, **self.robot_options}
        for key, variable in fields.items():
            value = self.robot_config.get(key)
            if value is None and key in workstation.ROBOT_ADVANCED_FIELDS:
                value = getattr(workstation.Settings, key)
            variable.set("" if value is None else str(value))

    def robot_values(self) -> Record:
        speed = self.speed.get().strip()
        values = dict(
            self.robot_config,
            host=self.host.get().strip() or None,
            speed=int(speed) if speed else None,
            axes=self.axes.get().strip() or None,
        )
        fields = {key: float(variable.get()) for key, variable in self.robot_options.items()}
        if not np.isfinite(list(fields.values())).all() or min(fields.values()) <= 0:
            raise ValueError("Robot tolerances and timing must be positive")
        values.update(fields)
        if all(values[key] is not None for key in ("host", "speed", "axes")):
            workstation.Settings.from_mapping(values)
        return values

    def save_settings(self) -> None:
        if self.future is not None:
            return
        try:
            robot = self.robot_values()
            intrinsics = self.entered_intrinsics()
            depth_range = self.entered_depth_range()
            preferences = dict(
                robot_path=self.config,
                serial=self.serial.get().strip(),
                output=self.output.get().strip(),
                matrix_unit=self.matrix_unit.get(),
                cloud_unit=self.cloud_unit.get(),
                layers=self.entered_layers(),
                sampling=self.sampling_options(),
                cloud_transform=None if self.cloud_transform is None else np.asarray(self.cloud_transform).tolist(),
            )
            workstation.save_workstation_settings(robot, preferences, intrinsics=intrinsics, depth_range=depth_range)
            self.robot_config = robot
        except Exception as error:
            self.error(error)
            return
        self.status.set("Workstation settings saved")

    def settings_window(self, title: str) -> tuple[tk.Toplevel, ttk.Frame]:
        window = tk.Toplevel(self.root, bg=sim_ui.BACKGROUND)
        window.title(title)
        window.transient(self.root)
        content = ttk.Frame(window, padding=16)
        content.pack(fill="both", expand=True)
        window.grab_set()
        return window, content

    def edit_robot_options(self) -> None:
        if self.robot is not None or self.future is not None:
            return
        window, content = self.settings_window("Robot options")
        button(form_row(content), "Load robot JSON", self.choose_config)
        row = form_row(content)
        button(row, "Import B to Base", partial(self.load_robot_matrix, "T_base_B"))
        button(row, "Import flange/TCP", partial(self.load_robot_matrix, "T_F_tcp"))
        note(content, "Import calibrated T_base_B or T_F_tcp. Matrix translations use mm.")
        for key, label in workstation.ROBOT_ADVANCED_FIELDS.items():
            field(content, label, self.robot_options[key])
        button(form_row(content), "Done", window.destroy, primary=True)

    def load_robot_matrix(self, key: str) -> None:
        path = filedialog.askopenfilename(parent=self._dialog_parent() or self.root, filetypes=MATRIX_FILES)
        if path:
            try:
                self.robot_config[key] = workstation.read_transform_file(path, key).tolist()
            except (OSError, TypeError, ValueError) as error:
                self.error(error)
                return
            self.status.set(f"Loaded {key}  /  {Path(path).name}")

    def toggle_robot(self) -> None:
        if self.future is not None:
            return
        if self.robot is not None:
            if self.connection is None:
                raise RuntimeError("Missing robot connection")
            self.worker(partial(self.connection.__exit__, None, None, None), self.disconnected, "Disconnecting")
            return
        try:
            settings = workstation.Settings.from_mapping(self.robot_values())
        except Exception as error:
            self.error(error)
            return
        self.worker(partial(_open_robot, settings), self.connected, "Connecting to RoboFlow")

    def connected(self, link: tuple[AbstractContextManager[Robot], Robot, FloatArray]) -> None:
        self.connection, self.robot, joints = link
        self.status.set(f"Connected  /  {self.robot.settings.host}")
        _select(self.views, self.robot_tab)
        self.show_joints(joints)
        self.render_pose_list()

    def disconnected(self, _: object) -> None:
        self.connection = self.robot = None
        self.status.set("Offline")
        if self.cloud.scene is not None and self.cloud.scene.camera is not None:
            self._clear_scene()
        self.render_pose_list()
        self.model_view.close()
        if self.world is not None:
            self.world.close()
            self.world = None
        self.model_view.image.configure(image="", text="Connect the robot to display joint feedback")

    def poll_feedback(self) -> None:
        if self.robot is not None and self.future is None and self.feedback is None and not self.closing:
            self.feedback = self.executor.submit(self.robot.read_joints)
        self.root.after(600, self.poll_feedback)

    def show_joints(self, joints: FloatArray) -> None:
        if self.closing:
            return
        if self.world is None:
            load_config = service("simulation").load_config
            World = service("simulation").World

            try:
                world = World(load_config())
                for index in range(world.model.ngeom):
                    if not (world.model.geom(index).name or "").startswith("vis_"):
                        world.model.geom_group[index] = 5
                self.model_view.attach(world)
                self.model_view.cam.lookat[:] = [0.16, 0, 0.30]
                self.model_view.cam.distance = 1.4
                self.model_view.cam.azimuth = 135
                self.model_view.cam.elevation = -18
                self.world = world
            except Exception as error:
                if "world" in locals():
                    world.close()
                self.model_view.close()
                self.model_view.image.configure(text=f"3D viewport unavailable\n{error}")
                return
        self.world.set_q(np.deg2rad(joints))
        self.model_view.sync(force=True)

    def show_image(self, value: tuple[np.typing.NDArray[np.uint8], str]) -> None:
        pixels, caption = value
        self.camera_view.show(Image.fromarray(pixels), caption)

    def read_tcp(self) -> None:
        if self.future is not None or self.robot is None:
            return
        robot = self.robot

        def read() -> list[float]:
            settings = robot.settings
            flange = robot.read_flange()
            pose: list[float] = workstation.matrix_to_euler_pose(
                settings.T_base_B @ flange @ settings.T_F_tcp, axes=settings.axes, length_unit="mm", angle_unit="deg"
            )

            return pose

        def display_pose(pose: list[float]) -> None:
            self.tcp.set(" ".join(f"{v:.3f}" for v in pose))
            self.status.set("TCP pose read")

        self.worker(
            read,
            display_pose,
            "Reading TCP pose",
        )

    def move_tcp(self) -> None:
        if self.future is not None or self.robot is None:
            return
        try:
            coords = self.vector(self.tcp.get(), 6)
            target = workstation._controller_pose_matrix(coords, self.robot.settings.axes)
        except Exception as error:
            self.error(error)
            return
        if not messagebox.askokcancel(
            "Move robot", f"Move to this verified controller TCP pose?\n{self.tcp.get()}", parent=self.root
        ):
            return
        self.worker(
            partial(self.robot.move_and_wait, target, cancel=self.cancel, on_joints=partial(self.publish, "joints")),
            lambda _: self.status.set("Robot settled at TCP target"),
            "Moving to TCP target",
        )

    @staticmethod
    def vector(value: str, n: int) -> list[float]:
        numbers = [float(word) for word in value.replace(",", " ").split()]
        if len(numbers) != n or not np.isfinite(numbers).all():
            raise ValueError(f"Enter {n} finite values")
        return numbers

    def camera_serial(self) -> str | None:
        serial = self.serial.get().strip()
        if not serial:
            raise ValueError("Enter the RealSense serial number")
        return serial

    def load_hand_eye(self) -> None:
        if self.future is not None:
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=MATRIX_FILES)
        if not path:
            return
        try:
            workstation.import_hand_eye(path, self.matrix_unit.get())
        except Exception as error:
            self.error(error)
            return
        if self.cloud.scene is not None and self.cloud.scene.camera is not None:
            self._clear_scene()
        self._invalidate()
        self.status.set(f"Saved camera.T_FC  /  {Path(path).name}")

    def entered_intrinsics(self) -> Record:
        rgb = {
            key: workstation.entered_number(value.get(), f"RGB {key} in Settings → Camera options")
            for key, value in self.intrinsics.items()
        }
        return dict(workstation.checked_intrinsics(rgb))

    def entered_depth_range(self) -> list[float]:
        values = [
            workstation.entered_number(variable.get(), f"{label} depth (mm) in Settings → Camera options")
            for label, variable in zip(("Near", "Far"), self.depth_limits, strict=False)
        ]
        return list(workstation.checked_depth_range(values))

    def detect_camera(self) -> None:
        if self.future is not None:
            return

        def apply(result: tuple[str, Record]) -> None:
            serial, intrinsics = result
            if self.serial.get().strip() != serial:
                self.serial.set(serial)
            for key, value in intrinsics.items():
                self.intrinsics[key].set(str(value))
            self.status.set("Loaded RGB intrinsics from RealSense")

        self.worker(partial(workstation.read_camera_setup, self.serial.get().strip()), apply, "Reading RealSense")

    def edit_camera_options(self) -> None:
        if self.future is not None:
            return
        window, content = self.settings_window("Camera options")
        section(content, "RGB intrinsics (pixels)")
        for keys in (("width", "height"), ("fx", "fy"), ("cx", "cy")):
            row = form_row(content)
            for key in keys:
                field(row, key, self.intrinsics[key], compact=True)
        section(content, "Allowed depth (mm)")
        row = form_row(content)
        for label, limit in zip(("Near", "Far"), self.depth_limits, strict=False):
            field(row, label, limit, compact=True)
        button(form_row(content), "Done", window.destroy, primary=True)

    def load_cloud(self) -> None:
        if self.future is not None:
            return
        unit = self.cloud_unit.get()
        if unit not in ("m", "mm"):
            self.error("Choose the point-cloud file unit before importing")
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=[("Point cloud", ("*.pcd", "*.ply"))])
        if path:
            self.worker(
                partial(workstation.import_scene, path, unit, self.cloud_transform),
                partial(self.show_scene, title=Path(path).name),
                "Reading point cloud",
            )

    def load_cloud_transform(self) -> None:
        if self.future is not None:
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=MATRIX_FILES)
        if path:
            try:
                self.cloud_transform = workstation.read_transform_file(path, "T_B_cloud")
            except Exception as error:
                self.error(error)
                return
            self.status.set("T_B_cloud loaded for the next point-cloud import")

    def clear_cloud_transform(self) -> None:
        self.cloud_transform = None
        self.status.set("Next point cloud will be read in workcell B")

    def show_scene(self, scene: CloudScene, *, title: str) -> None:
        self.tray_z.set("")
        self.cloud.load(scene)
        self.tray_height_entry.configure(state="disabled")
        width, length, height = self.cloud.bounds[1] - self.cloud.bounds[0]
        self.scene_size.set(f"Scene XYZ span: {width:.4g} × {length:.4g} × {height:.4g} mm")
        self._invalidate()
        if scene.rgb is not None:
            self.show_image((scene.rgb, title))
        self.show_orbit()
        self.status.set(f"{title}  /  {len(scene.xyz_mm):,} points")

    def capture_scene(self) -> None:
        if self.future is not None or self.robot is None:
            return
        try:
            serial = self.camera_serial()
        except ValueError as error:
            self.error(error)
            return

        def accept(scene: CloudScene) -> None:
            if self.serial.get().strip() != serial:
                self.status.set("Camera changed during capture. Capture the workcell again.")
                return
            self.show_scene(scene, title="Live workcell")

        self._clear_scene()
        self.worker(partial(workstation.capture_scene, self.robot, serial), accept, "Capturing workcell point cloud")

    def preview_cloud(self) -> None:
        if self.future is not None or self.closing:
            return
        robot = self.robot
        preview = CloudPreview(self.root, self.cancel, camera_frame=robot is None)

        def finished(error: Exception | None) -> None:
            was_open = preview.window.winfo_exists()
            preview.close()
            if self.closing:
                return
            if was_open and error is not None:
                self.error(error)
            else:
                self.status.set("Point cloud preview closed")

        self.worker(
            partial(preview.stream, robot, self.serial.get().strip()), finished, "RealSense point cloud preview"
        )

    def save_cloud(self) -> None:
        scene = self.cloud.scene
        if scene is None:
            self.error("Capture the workcell first")
            return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            defaultextension=".ply",
            initialfile="scene.ply",
            filetypes=[("PLY point cloud", "*.ply"), ("NumPy", "*.npz")],
        )
        if path:
            try:
                if Path(path).suffix.lower() == ".npz":
                    np.savez_compressed(path, xyz_B_mm=scene.xyz_mm, rgb=scene.colors)
                else:
                    workstation.write_ply(path, scene.xyz_mm, scene.colors)
                self.status.set(f"Point cloud saved  /  {Path(path).name}")
            except OSError as error:
                self.error(error)

    def _camera_changed(self) -> None:
        if self.cloud.scene is not None and self.cloud.scene.camera is not None:
            self._clear_scene()

    def _clear_scene(self) -> None:
        self.cloud.clear()
        self.tray_height_entry.configure(state="disabled")
        self.scene_size.set("")
        self._invalidate()

    def scene_tab_changed(self, _event: tk.Event[tk.Misc]) -> None:
        if _select(self.steps) != self.scene_step and self.cloud.mode is not None:
            self.cloud.tool(None)
            self.tray_height_entry.configure(state="disabled")

    def select_tool(self, tool: str, axis: int, *, new_box: bool = False) -> None:
        if _select(self.steps) != self.scene_step:
            return
        if self.cloud.scene is None:
            self.status.set("Import or capture a point cloud first")
            return
        self.show_cloud_axis(axis)
        self.cloud.tool(tool, new_box=new_box)
        self.tray_height_entry.configure(state="normal" if tool == "height" else "disabled")

    def select_box(self, region: str) -> None:
        self.select_tool(region, 1, new_box=getattr(self.cloud, region) is None)

    def redraw_box(self) -> None:
        region = self.cloud.mode
        if region not in ("food", "tray"):
            self.status.set("Select Food box or Tray box first")
            return
        self.select_tool(region, 1, new_box=True)

    def show_orbit(self) -> None:
        self.show_cloud_axis(None)

    def show_cloud_axis(self, axis: int | None) -> None:
        _select(self.views, self.cloud_tab)
        self.cloud.view(axis)

    def fit_scene_view(self) -> None:
        _select(self.views, self.cloud_tab)
        self.cloud.reset_view()

    def edit_sampling(self) -> None:
        if self.sampling_window is not None and self.sampling_window.winfo_exists():
            self.sampling_window.lift()
            return
        window = self.sampling_window = tk.Toplevel(self.root, bg=sim_ui.BACKGROUND)
        window.title("Sampling options")
        window.transient(self.root)
        content = ttk.Frame(window, padding=16)
        content.pack(fill="both", expand=True)
        for key, label in workstation.SAMPLING_FIELDS.items():
            field(content, label, self.sampling_fields[key])
        note(content, "Leave blank to use the tray bounds and the planner configuration defaults.")
        button(form_row(content), "Done", window.destroy, primary=True)

    def sampling_options(self) -> Record:
        overrides = {}
        for key, variable in self.sampling_fields.items():
            text = variable.get().strip()
            if not text:
                continue
            if key in ("x_B", "y_B"):
                try:
                    overrides[key] = self.vector(text, 2)
                except ValueError as error:
                    raise ValueError(f"{workstation.SAMPLING_FIELDS[key]} needs two finite numbers") from error
            else:
                convert = int if key == "max_attempts_per_height" else float
                overrides[key] = workstation.entered_number(text, workstation.SAMPLING_FIELDS[key], convert)
        return overrides

    def entered_layers(self) -> list[tuple[float, int]]:
        if not self.layer_rows:
            raise ValueError("Add at least one sampling layer")
        layers = []
        heights = set()
        for i, (_, height_field, count_field) in enumerate(self.layer_rows, 1):
            height = workstation.entered_number(height_field.get(), f"layer {i} Height (mm)")
            count = workstation.entered_number(count_field.get(), f"layer {i} Photos", int)
            if height <= 0 or count < 1:
                raise ValueError(f"Layer {i}: Height and Photos must be positive")
            if height in heights:
                raise ValueError(f"Layer {i}: Height duplicates an earlier layer")
            heights.add(height)
            layers.append((height, count))
        return layers

    def roi_changed(self, region: str) -> None:
        if region == "tray_z":
            self.tray_z.set(f"{self.cloud.tray_z:.2f}")
        else:
            self._invalidate()

    def tray_height_changed(self, *_: object) -> None:
        try:
            height = float(self.tray_z.get())
        except ValueError:
            height = float("nan")
        self.cloud.set_tray_height(height if np.isfinite(height) else None)
        self._invalidate()
        self.cloud.draw()

    def _invalidate(self) -> None:
        self.plan = None
        self.plan_status.set("Generate poses after setting both regions and the sampling layers.")
        if hasattr(self, "targets"):
            self.targets.delete(0, "end")
        if hasattr(self, "cloud"):
            self.cloud.clear_poses()
        if hasattr(self, "stop_button"):
            self.refresh()

    def planning_tray_height(self) -> float | None:
        try:
            return float(workstation.entered_number(self.tray_z.get(), "Tray surface Z (mm)"))
        except ValueError as error:
            message = f"{error}. Use Scene → Pick tray Z to click the tray surface or type its height."
            _select(self.steps, self.scene_step)
            self.show_cloud_axis(2)
            self.plan_status.set(message)
            self.error(message)
            self.root.after_idle(self.pick_tray_button.focus_set)
            return None

    def plan_views(self) -> None:
        if self.future is not None:
            return
        self._invalidate()
        try:
            scene = self.cloud.scene
            if scene is None or self.cloud.food is None or self.cloud.tray is None:
                raise ValueError("Load a scene and select both Food and Tray regions")
            tray_z = self.planning_tray_height()
            if tray_z is None:
                return
            if not self.cloud.food_z_confirmed:
                raise ValueError("Adjust the food box height in 3D view or Side XZ before generating poses")
            layers = self.entered_layers()
            result = workstation.make_plan(
                scene,
                self.cloud.food,
                self.cloud.tray,
                tray_z,
                layers,
                intrinsics=self.entered_intrinsics(),
                sampling=self.sampling_options(),
                depth_range=self.entered_depth_range(),
            )
            raw, points, achieved = result
            self.plan = (raw, points, [count for _, count in layers]) if points else None
            self.plan_status.set(workstation.plan_summary(layers, achieved, self.cloud.tray))
            self.render_pose_list()
            self.cloud.set_poses(points, raw["camera"]["rgb"])
            self.show_orbit()
            self.refresh()
        except Exception as error:
            self.plan_status.set(str(error))
            self.error(error)

    def render_pose_list(self) -> None:
        self.targets.delete(0, "end")
        if self.plan is None:
            return
        settings = self.robot.settings if self.robot else None
        for point in self.plan[1]:
            pose = (
                workstation.matrix_to_euler_pose(
                    settings.tcp_target(point), axes=settings.axes, length_unit="mm", angle_unit="deg"
                )
                if settings
                else point.pose
            )
            self.targets.insert("end", f"{point.id}   " + "  ".join(f"{v:7.1f}" for v in pose))

    def highlight_pose(self, _event: tk.Event[tk.Misc]) -> None:
        selected: Callable[[], tuple[int, ...]] = self.targets.curselection
        selection = selected()
        self.cloud.highlight(selection[0] if selection else None)

    def publish(self, name: str, value: object) -> None:
        self.events.put((name, value))

    def run(self) -> None:
        if self.future is not None or self.robot is None or self.plan is None:
            return
        raw, points, counts = self.plan
        try:
            serial = self.camera_serial()
            path = self.output.get().strip()
            if not path:
                raise ValueError("Enter a new capture output directory")
            output = Path(path)
            if output.exists():
                raise FileExistsError(f"Capture output already exists: {output}")
        except Exception as error:
            self.error(error)
            return
        if not messagebox.askokcancel(
            "Start physical capture",
            f"Run {len(points)} of {sum(counts)} requested poses?\n"
            "Confirm the start pose, reachability and paths on the controller.",
            parent=self.root,
        ):
            return
        _select(self.views, self.image_tab)
        self.worker(
            partial(
                workstation.collect,
                self.robot,
                serial,
                output,
                self.cloud.scene,
                raw,
                points,
                counts,
                self.publish,
                self.cancel,
            ),
            lambda arrivals: self.status.set(f"Saved {len(arrivals)} views  /  {output}"),
            "Acquiring RGB-D images",
        )

    def request_stop(self) -> None:
        self.cancel.set()
        self.status.set("Stop requested")

    def close(self) -> None:
        if self.future is not None or self.feedback is not None:
            self.request_stop()
            self.closing = True
            return
        self.finish_close()

    def finish_close(self) -> None:
        if self.connection is not None:
            self.connection.__exit__(None, None, None)
        self.executor.shutdown(wait=False)
        self.model_view.close()
        if self.world is not None:
            self.world.close()
        self.root.destroy()


def main() -> int:
    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise SystemExit(f"Viewpoint Workstation requires a Tk desktop display: {error}") from error
    Workstation(root)
    root.mainloop()
    return 0
