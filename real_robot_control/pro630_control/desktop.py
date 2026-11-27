"""Physical myCobot Pro 630 and RealSense acquisition desktop."""

from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from queue import Empty, SimpleQueue
from threading import Event
import json
import tkinter as tk
from tkinter import filedialog, font as tkfont, messagebox, ttk

import numpy as np
from PIL import Image

from viewpoint_planning import matrix_to_euler_pose
from viewpoint_planning.config import validate_config
from viewpoint_sim import desktop as sim_ui

from .camera import open_realsense, save_capture
from .cloud_io import write_ply
from .cloud_view import CloudView
from .controller import Settings, _controller_pose_matrix, connect_robot, execute_connected
from .desktop_settings import (
    PREFERENCES_PATH, ROBOT_ADVANCED_FIELDS, ROBOT_PATH, SAMPLING_FIELDS, read_camera_setup,
    read_preferences, read_robot_config,
)
from .workcell import (
    INTRINSICS_KEYS, Rectification, capture_scene, checked_depth_range, checked_intrinsics, import_hand_eye,
    import_scene, make_plan, read_planning_config, read_transform_file, set_camera_config,
    stream_signature, write_json,
)

MATRIX_FILES = [("Matrix", ("*.json", "*.txt", "*.csv"))]


def entered_number(text, label, convert=float):
    if not text.strip():
        raise ValueError(f"Enter {label}")
    try:
        value = convert(text)
    except ValueError as error:
        kind = "a whole number" if convert is int else "a number"
        raise ValueError(f"{label} must be {kind}") from error
    if convert is float and not np.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return value


def plan_summary(layers, achieved, tray_xy):
    requested = sum(count for _, count in layers)
    generated = sum(achieved.values())
    per_layer = "   ·   ".join(f"{height:g} mm: {achieved.get(i, 0)}/{count}"
                              for i, (height, count) in enumerate(layers))
    summary = f"Generated {generated}/{requested} poses\n{per_layer}"
    if generated < requested:
        width, length = np.ptp(tray_xy, axis=0)
        summary += f"\nTray XY: {width:.4g} × {length:.4g} mm. Check cloud units and sampling options."
    return summary


def _open_robot(settings):
    connection = connect_robot(settings)
    robot = connection.__enter__()
    try:
        joints = robot.read_joints()
    except BaseException:
        connection.__exit__(None, None, None)
        raise
    return connection, robot, joints


def _collect(robot, serial, output, scene, raw_config, points, counts, publish, cancel):
    cfg = validate_config(raw_config)
    if output.exists():
        raise FileExistsError(f"Capture output already exists: {output}")
    rgb = cfg["camera"]["rgb"]
    with open_realsense(serial, rgb_size=(rgb["width"], rgb["height"])) as camera:
        metadata, _, _ = camera.capture()
        signature = stream_signature(metadata)
        if scene.camera is not None and (scene.camera["serial"] != metadata["serial"]
                or not np.allclose(scene.camera["T_CD"], metadata["T_CD"], atol=1e-6)):
            raise RuntimeError("Camera or its depth-to-color calibration changed; recapture the workcell")
        rectified = Rectification(metadata["rgb"], target=rgb)
        rectified.verify_food_coverage(points)
        if cancel.is_set():
            raise InterruptedError("Acquisition cancelled")
        output.mkdir(parents=True)
        plan = {
            "config": raw_config, "counts_by_layer": counts,
            "points": [{"id": point.id, "height_index": point.height_index,
                        "T_BC_target": point.candidate.T_BC_target,
                        "T_BF_target": point.candidate.T_BF_target,
                        "controller_tcp_mm_deg": matrix_to_euler_pose(
                            robot.settings.tcp_target(point), axes=robot.settings.axes,
                            length_unit="mm", angle_unit="deg")}
                       for point in points],
        }
        (output / "plan.json").write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")

        def capture(arrival):
            metadata, images, _ = camera.capture()
            if stream_signature(metadata) != signature:
                raise RuntimeError("RealSense stream changed during acquisition")
            display = rectified.apply(images["rgb"])
            if rectified.maps is not None:
                images["rgb_rectified"] = display
                images["depth_rectified_z16"] = rectified.apply(images["depth_aligned_z16"], depth=True)
                metadata["rgb_rectified"] = rectified.intrinsics
            save_capture(output, arrival, metadata, images)
            publish("image", (display, f"Saved {arrival.id}"))

        return execute_connected(robot, points, cfg, on_capture=capture, cancel=cancel,
                                 on_joints=partial(publish, "joints"))


class Workstation:
    DEFAULT_FONT_SIZE = 13

    def __init__(self, root):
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
        planning = read_planning_config()
        preferences = read_preferences(planning)
        self.cloud_transform = preferences["cloud_transform"]
        self.initial_layers = preferences["layers"]
        self.closing = False
        self.layer_rows = []
        self.motion_controls = []
        self.status = tk.StringVar(value="Offline")
        self.plan_status = tk.StringVar(value="Load a scene and select both regions.")
        self.config = preferences["robot_path"]
        try:
            self.robot_config = read_robot_config(self.config)
        except FileNotFoundError:
            self.config = str(ROBOT_PATH)
            self.robot_config = read_robot_config(self.config)
            self.status.set("Saved robot settings file missing. Loaded the default file.")
        self.host, self.speed, self.axes = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self.robot_options = {key: tk.StringVar() for key in ROBOT_ADVANCED_FIELDS}
        self.fill_robot_fields()
        self.serial = tk.StringVar(value=preferences["serial"])
        self.tcp = tk.StringVar()
        self.matrix_unit = tk.StringVar(value=preferences["matrix_unit"])
        self.cloud_unit = tk.StringVar(value=preferences["cloud_unit"])
        self.scene_size = tk.StringVar()
        camera = planning["camera"]
        rgb = camera.get("rgb", {})
        self.intrinsics = {key: tk.StringVar(value=str(rgb.get(key, ""))) for key in INTRINSICS_KEYS}
        depth_range = camera.get("depth_range", camera.get("depth_range_mm"))
        if depth_range is None:
            depth_range = 1000 * np.asarray(camera.get("depth_range_m", (.07, .5)))
        self.depth_limits = [tk.StringVar(value=str(limit)) for limit in depth_range]
        self.sampling_fields = {}
        for key in SAMPLING_FIELDS:
            value = preferences["sampling"].get(key, "")
            text = " ".join(map(str, value)) if isinstance(value, list) else str(value)
            self.sampling_fields[key] = tk.StringVar(value=text)
        self.tray_z = tk.StringVar()
        self.output = tk.StringVar(value=preferences["output"])
        self._layout()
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

    def set_fonts(self):
        family = sim_ui._configure_theme(self.root, ttk, font_size=self.font_size)
        tkfont.nametofont("TkDefaultFont", root=self.root).configure(family=family, size=self.font_size)
        tkfont.nametofont("TkTextFont", root=self.root).configure(family=family, size=self.font_size)
        tkfont.nametofont("TkFixedFont", root=self.root).configure(size=self.font_size)

    def resize_text(self, event):
        if event.keysym == "0":
            self.font_size = self.DEFAULT_FONT_SIZE
        else:
            step = -1 if event.keysym == "minus" else 1
            self.font_size = max(11, min(17, self.font_size + step))
        self.set_fonts()
        self.body.sashpos(0, 490 + 20 * (self.font_size - self.DEFAULT_FONT_SIZE))
        self.cloud.draw()
        return "break"

    def _layout(self):
        frame = ttk.Frame(self.root, padding=(20, 16))
        frame.pack(fill="both", expand=True)
        header = ttk.Frame(frame)
        header.pack(fill="x", pady=(0, 14))
        ttk.Label(header, text="Viewpoint Workstation", style="Heading.TLabel").pack(side="left")
        self.save_button = self.button(header, "Save settings", self.save_settings)
        self.save_button.pack(side="right", padx=(12, 0))
        ttk.Label(header, textvariable=self.status, style="Muted.TLabel", wraplength=335).pack(side="right")
        self.body = ttk.Panedwindow(frame, orient="horizontal")
        self.body.pack(fill="both", expand=True)
        left, right = ttk.Frame(self.body, width=490), ttk.Frame(self.body, width=740)
        self.body.add(left, weight=0)
        self.body.add(right, weight=1)
        self.steps = ttk.Notebook(left)
        self.steps.pack(fill="both", expand=True, padx=(0, 10))
        self.views = ttk.Notebook(right)
        self.views.pack(fill="both", expand=True)

        setup = self.tab(self.steps, "Settings", scrollable=True)
        roi = self.tab(self.steps, "Scene", scrollable=True)
        self.scene_step = self.steps.tabs()[-1]
        capture = self.tab(self.steps, "Plan & Capture")
        self.robot_tab = self.tab(self.views, "Robot")
        self.cloud_tab = self.tab(self.views, "Point Cloud")
        self.image_tab = self.tab(self.views, "Camera")

        self.model_view = sim_ui.SceneViewport(self.robot_tab, tk, ttk, title="Pro 630 Joint Feedback")
        self.model_view.frame.pack(fill="both", expand=True)
        self.model_view.image.configure(text="Connect the robot to display joint feedback",
                                        fg=sim_ui.TEXT, font="TkDefaultFont")
        self.cloud = CloudView(self.cloud_tab, self.roi_changed, self.error)
        self.cloud.pack(fill="both", expand=True)
        self.camera_view = sim_ui.CameraPreview(self.image_tab, tk, ttk)
        self.camera_view.frame.pack(fill="both", expand=True)
        self.camera_view.image.configure(fg=sim_ui.TEXT, font="TkDefaultFont")

        self.section(setup, "Robot")
        self.host_entry = self.field(setup, "RoboFlow host", self.host)
        row = self.row(setup)
        self.speed_entry = self.field(row, "Speed", self.speed, compact=True)
        self.axes_entry = self.field(row, "Euler sequence", self.axes, compact=True)
        row = self.row(setup)
        self.link_button = self.button(row, "Connect", self.toggle_robot, primary=True)
        self.robot_details_button = self.button(row, "Robot options", self.edit_robot_options)

        self.section(setup, "Camera")
        self.field(setup, "RealSense serial number", self.serial)
        row = self.row(setup)
        self.button(row, "Read camera", self.detect_camera)
        self.button(row, "Camera options", self.edit_camera_options)
        row = self.row(setup)
        self.button(row, "Import T_FC", self.load_hand_eye)
        self.unit_picker(row, self.matrix_unit)

        self.section(setup, "TCP positioning")
        self.field(setup, "X Y Z RX RY RZ   /   mm, deg", self.tcp)
        row = self.row(setup)
        self.button(row, "Read TCP", self.read_tcp, motion=True)
        self.button(row, "Move to TCP", self.move_tcp, motion=True)

        self.section(roi, "Scene")
        row = self.row(roi)
        self.button(row, "Import PCD / PLY", self.load_cloud, primary=True)
        self.unit_picker(row, self.cloud_unit, placeholder=True)
        ttk.Label(roi, textvariable=self.scene_size, style="Muted.TLabel").pack(anchor="w")
        row = self.row(roi)
        self.button(row, "Set cloud transform", self.load_cloud_transform)
        self.button(row, "Clear transform", self.clear_cloud_transform)
        row = self.row(roi)
        self.button(row, "Capture workcell", self.capture_scene, motion=True)
        self.button(row, "Save point cloud", self.save_cloud)
        self.note(roi, "Use workcell B XYZ, or load T_B_cloud before importing. Workcell +Z points up.")
        self.section(roi, "Select regions in the point cloud")
        row = self.row(roi)
        self.button(row, "Food box", partial(self.select_box, "food"))
        self.button(row, "Tray box", partial(self.select_box, "tray"))
        self.button(row, "Redraw box", self.redraw_box)
        row = self.row(roi)
        self.button(row, "Top XY", partial(self.select_tool, "food", 1))
        self.button(row, "Side XZ", partial(self.select_tool, "food", 2))
        self.button(row, "Pick tray Z", partial(self.select_tool, "height", 2))
        row = self.row(roi)
        self.button(row, "3D view", self.show_orbit)
        self.button(row, "Fit view", self.fit_scene_view)
        self.tray_height_entry = self.field(roi, "Tray surface Z in workcell B (mm)", self.tray_z)
        self.note(roi, "Click an existing box to select it. Drag square handles to resize it or "
                       "the center handle to move it.")

        self.section(capture, "Sampling layers")
        self.note(capture, "Heights are measured above the tray surface.")
        table = self.row(capture)
        ttk.Label(table, text="Height (mm)        Photos").pack(anchor="w")
        table = self.row(capture)
        canvas = tk.Canvas(table, bg=sim_ui.BACKGROUND, height=128, highlightthickness=0)
        scroll = ttk.Scrollbar(table, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        self.layers = ttk.Frame(canvas)
        canvas.create_window(0, 0, window=self.layers, anchor="nw")
        self.layers.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        for height, count in self.initial_layers:
            self.add_layer(height, count)
        row = self.row(capture)
        self.button(row, "Add layer", self.add_layer)
        self.button(row, "Remove last", self.remove_layer)
        self.button(row, "Sampling options", self.edit_sampling)
        self.field(capture, "New output directory", self.output)
        row = self.row(capture)
        self.button(row, "Generate poses", self.plan_views)
        self.run_button = self.button(row, "Run capture", self.run, motion=True, primary=True)
        self.stop_button = self.button(row, "Stop", self.request_stop, style="Stop.TButton")
        ttk.Label(capture, textvariable=self.plan_status, wraplength=400).pack(anchor="w", pady=8)
        results = ttk.Frame(capture)
        results.pack(fill="both", expand=True)
        results.rowconfigure(0, weight=1)
        results.columnconfigure(0, weight=1)
        self.targets = tk.Listbox(results, bg=sim_ui.VIEWPORT, fg=sim_ui.TEXT,
                                  selectbackground="#324967", selectforeground="#FFFFFF",
                                  relief="flat", font="TkFixedFont", width=1, height=5)
        self.targets.grid(row=0, column=0, sticky="nsew")
        vertical = ttk.Scrollbar(results, orient="vertical", command=self.targets.yview)
        horizontal = ttk.Scrollbar(results, orient="horizontal", command=self.targets.xview)
        vertical.grid(row=0, column=1, sticky="ns")
        horizontal.grid(row=1, column=0, sticky="ew")
        self.targets.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
        self.targets.bind("<<ListboxSelect>>", self.highlight_pose)

    def tab(self, notebook, name, *, scrollable=False):
        page = ttk.Frame(notebook, padding=12 if not scrollable else 0)
        notebook.add(page, text=name)
        if not scrollable:
            return page
        canvas = tk.Canvas(page, bg=sim_ui.BACKGROUND, highlightthickness=0, width=1, height=1)
        scrollbar = ttk.Scrollbar(page, orient="vertical", command=canvas.yview)
        scrollbar.pack(side="right", fill="y")
        canvas.pack(side="left", fill="both", expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        content = ttk.Frame(canvas, padding=12)
        window = canvas.create_window(0, 0, window=content, anchor="nw")
        content.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(window, width=event.width))
        return content

    def row(self, parent):
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(3, 4))
        return row

    def section(self, parent, text):
        ttk.Label(parent, text=text, style="Section.TLabel").pack(anchor="w", pady=(9, 4))

    def note(self, parent, text):
        ttk.Label(parent, text=text, style="Muted.TLabel", wraplength=365).pack(anchor="w", pady=(3, 6))

    def unit_picker(self, parent, variable, *, placeholder=False):
        if placeholder and not variable.get():
            variable.set("File unit")
        ttk.Combobox(parent, values=("mm", "m"), textvariable=variable,
                     width=9 if placeholder else 5, state="readonly").pack(side="left", padx=4)

    def field(self, parent, label, value, *, compact=False):
        frame = ttk.Frame(parent)
        frame.pack(side="left" if compact else "top", fill="x", padx=(0, 5), pady=(0, 5))
        ttk.Label(frame, text=label, style="Muted.TLabel").pack(anchor="w", pady=(0, 3))
        entry = ttk.Entry(frame, textvariable=value, width=9 if compact else 30,
                          style="Studio.TEntry")
        entry.pack(fill="x")
        return entry

    def button(self, row, text, command, *, motion=False, primary=False, style=None):
        button = ttk.Button(row, text=text, command=command,
                            style=style or ("Primary.TButton" if primary else "Secondary.TButton"))
        button.pack(side="left", padx=(0, 5))
        if motion:
            self.motion_controls.append(button)
        return button

    def add_layer(self, height=450, count=8):
        row = self.row(self.layers)
        values = tk.StringVar(value=str(height)), tk.StringVar(value=str(count))
        self.layer_rows.append((row, *values))
        for value in values:
            ttk.Entry(row, textvariable=value, width=12, style="Studio.TEntry").pack(side="left", padx=(0, 8))
            value.trace_add("write", lambda *_: self._invalidate())
        self._invalidate()

    def remove_layer(self):
        if len(self.layer_rows) > 1:
            self.layer_rows.pop()[0].destroy()
            self._invalidate()

    def error(self, error):
        self.status.set(str(error))
        details = "\n".join([str(error), *getattr(error, "__notes__", ())])
        messagebox.showerror("Viewpoint Workstation", details, parent=self.root)

    def worker(self, task, done, text):
        if self.future is not None or self.closing:
            return
        self.cancel.clear()
        self.status.set(text)
        self.future = self.executor.submit(task)
        self.done = done
        self.refresh()

    def tick(self):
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
                if any(note.startswith("Could not confirm task_stop")
                       for note in getattr(error, "__notes__", ())):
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

    def refresh(self):
        connected = self.robot is not None
        idle = self.future is None
        self.link_button.configure(text="Disconnect" if connected else "Connect",
                                   state="normal" if idle else "disabled")
        self.save_button.configure(state="normal" if idle else "disabled")
        for widget in (self.host_entry, self.speed_entry, self.axes_entry, self.robot_details_button):
            widget.configure(state="normal" if idle and not connected else "disabled")
        for button in self.motion_controls:
            button.configure(state="normal" if idle and connected else "disabled")
        self.run_button.configure(state="normal" if idle and connected and self.plan else "disabled")
        self.stop_button.configure(state="normal" if not idle else "disabled")

    def choose_config(self):
        path = filedialog.askopenfilename(parent=self.root.grab_current() or self.root,
                                          filetypes=[("JSON", "*.json")])
        if path:
            try:
                config = read_robot_config(path)
            except (OSError, ValueError) as error:
                self.error(error)
                return
            self.config = path
            self.robot_config = config
            self.fill_robot_fields()
            self.status.set(f"Loaded robot settings  /  {Path(path).name}")

    def fill_robot_fields(self):
        fields = {"host": self.host, "speed": self.speed, "axes": self.axes, **self.robot_options}
        for key, variable in fields.items():
            value = self.robot_config.get(key)
            if value is None and key in ROBOT_ADVANCED_FIELDS:
                value = getattr(Settings, key)
            variable.set("" if value is None else str(value))

    def robot_values(self):
        speed = self.speed.get().strip()
        values = dict(self.robot_config, host=self.host.get().strip() or None,
                      speed=int(speed) if speed else None, axes=self.axes.get().strip() or None)
        fields = {key: float(variable.get()) for key, variable in self.robot_options.items()}
        if not np.isfinite(list(fields.values())).all() or min(fields.values()) <= 0:
            raise ValueError("Robot tolerances and timing must be positive")
        values.update(fields)
        if all(values[key] is not None for key in ("host", "speed", "axes")):
            Settings.from_mapping(values)
        return values

    def save_settings(self):
        if self.future is not None:
            return
        try:
            robot = self.robot_values()
            intrinsics = self.entered_intrinsics()
            depth_range = self.entered_depth_range()
            layers = self.entered_layers()
            options = self.sampling_options()
            planning = read_planning_config()
            planning["camera"].update(rgb=intrinsics, depth_range=depth_range)
            for key in ("depth_range_mm", "depth_range_m"):
                planning["camera"].pop(key, None)
            sampling = planning["sampling"]
            sampling.pop("heights_above_tray_mm", None)
            sampling.pop("tray_min_ratio_by_height", None)
            for key in ("x_B", "y_B"):
                if key in options:
                    sampling.pop(f"{key}_mm", None)
                    sampling.pop(f"{key}_m", None)
            sampling.update(heights_above_tray=[height for height, _ in layers], **options)
            validate_config(planning)
            preferences = dict(
                robot_path=self.config, serial=self.serial.get().strip(), output=self.output.get().strip(),
                matrix_unit=self.matrix_unit.get(), cloud_unit=self.cloud_unit.get(),
                layers=layers, sampling=options,
                cloud_transform=None if self.cloud_transform is None else np.asarray(self.cloud_transform).tolist(),
            )
            set_camera_config(intrinsics=intrinsics, depth_range=depth_range)
            write_json(self.config, robot)
            write_json(PREFERENCES_PATH, preferences)
            self.robot_config = robot
        except Exception as error:
            self.error(error)
            return
        self.status.set("Workstation settings saved")

    def settings_window(self, title):
        window = tk.Toplevel(self.root, bg=sim_ui.BACKGROUND)
        window.title(title)
        window.transient(self.root)
        content = ttk.Frame(window, padding=16)
        content.pack(fill="both", expand=True)
        window.grab_set()
        return window, content

    def edit_robot_options(self):
        if self.robot is not None or self.future is not None:
            return
        window, content = self.settings_window("Robot options")
        self.button(self.row(content), "Load robot JSON", self.choose_config)
        row = self.row(content)
        self.button(row, "Import B to Base", partial(self.load_robot_matrix, "T_base_B"))
        self.button(row, "Import flange/TCP", partial(self.load_robot_matrix, "T_F_tcp"))
        self.note(content, "Import calibrated T_base_B or T_F_tcp. Matrix translations use mm.")
        for key, label in ROBOT_ADVANCED_FIELDS.items():
            self.field(content, label, self.robot_options[key])
        self.button(self.row(content), "Done", window.destroy, primary=True)

    def load_robot_matrix(self, key):
        path = filedialog.askopenfilename(parent=self.root.grab_current() or self.root, filetypes=MATRIX_FILES)
        if path:
            try:
                self.robot_config[key] = read_transform_file(path, key).tolist()
            except (OSError, TypeError, ValueError) as error:
                self.error(error)
                return
            self.status.set(f"Loaded {key}  /  {Path(path).name}")

    def toggle_robot(self):
        if self.future is not None:
            return
        if self.robot is not None:
            self.worker(partial(self.connection.__exit__, None, None, None),
                        self.disconnected, "Disconnecting")
            return
        try:
            settings = Settings.from_mapping(self.robot_values())
        except Exception as error:
            self.error(error)
            return
        self.worker(partial(_open_robot, settings), self.connected, "Connecting to RoboFlow")

    def connected(self, link):
        self.connection, self.robot, joints = link
        self.status.set(f"Connected  /  {self.robot.settings.host}")
        self.views.select(self.robot_tab)
        self.show_joints(joints)
        self.render_pose_list()

    def disconnected(self, _):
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

    def poll_feedback(self):
        if self.robot is not None and self.future is None and self.feedback is None and not self.closing:
            self.feedback = self.executor.submit(self.robot.read_joints)
        self.root.after(600, self.poll_feedback)

    def show_joints(self, joints):
        if self.closing:
            return
        if self.world is None:
            from viewpoint_sim.config import load_config
            from viewpoint_sim.world import World

            try:
                world = World(load_config())
                for index in range(world.model.ngeom):
                    if not (world.model.geom(index).name or "").startswith("vis_"):
                        world.model.geom_group[index] = 5
                self.model_view.attach(world)
                self.model_view.cam.lookat[:] = [.16, 0, .30]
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

    def show_image(self, value):
        pixels, caption = value
        self.camera_view.show(Image.fromarray(pixels), caption)

    def read_tcp(self):
        if self.future is not None or self.robot is None:
            return
        robot = self.robot

        def read():
            settings = robot.settings
            flange = robot.read_flange()
            return matrix_to_euler_pose(settings.T_base_B @ flange @ settings.T_F_tcp,
                                        axes=settings.axes, length_unit="mm", angle_unit="deg")

        self.worker(read, lambda pose: (self.tcp.set(" ".join(f"{v:.3f}" for v in pose)),
                                       self.status.set("TCP pose read")), "Reading TCP pose")

    def move_tcp(self):
        if self.future is not None or self.robot is None:
            return
        try:
            coords = self.vector(self.tcp.get(), 6)
            target = _controller_pose_matrix(coords, self.robot.settings.axes)
        except Exception as error:
            self.error(error)
            return
        if not messagebox.askokcancel("Move robot", f"Move to this verified controller TCP pose?\n{self.tcp.get()}",
                                      parent=self.root):
            return
        self.worker(partial(self.robot.move_and_wait, target, cancel=self.cancel,
                            on_joints=partial(self.publish, "joints")),
                    lambda _: self.status.set("Robot settled at TCP target"), "Moving to TCP target")

    @staticmethod
    def vector(value, n):
        numbers = [float(word) for word in value.replace(",", " ").split()]
        if len(numbers) != n or not np.isfinite(numbers).all():
            raise ValueError(f"Enter {n} finite values")
        return numbers

    def camera_serial(self):
        serial = self.serial.get().strip()
        if not serial:
            raise ValueError("Enter the RealSense serial number")
        return serial

    def load_hand_eye(self):
        if self.future is not None:
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=MATRIX_FILES)
        if not path:
            return
        try:
            import_hand_eye(path, self.matrix_unit.get())
        except Exception as error:
            self.error(error)
            return
        if self.cloud.scene is not None and self.cloud.scene.camera is not None:
            self._clear_scene()
        self._invalidate()
        self.status.set(f"Saved camera.T_FC  /  {Path(path).name}")

    def entered_intrinsics(self):
        rgb = {key: entered_number(value.get(), f"RGB {key} in Settings → Camera options")
               for key, value in self.intrinsics.items()}
        return checked_intrinsics(rgb)

    def entered_depth_range(self):
        values = [entered_number(variable.get(), f"{label} depth (mm) in Settings → Camera options")
                  for label, variable in zip(("Near", "Far"), self.depth_limits)]
        return checked_depth_range(values)

    def detect_camera(self):
        if self.future is not None:
            return
        def apply(result):
            serial, intrinsics = result
            if self.serial.get().strip() != serial:
                self.serial.set(serial)
            for key, value in intrinsics.items():
                self.intrinsics[key].set(str(value))
            self.status.set("Loaded RGB intrinsics from RealSense")

        self.worker(partial(read_camera_setup, self.serial.get().strip()), apply, "Reading RealSense")

    def edit_camera_options(self):
        if self.future is not None:
            return
        window, content = self.settings_window("Camera options")
        self.section(content, "RGB intrinsics (pixels)")
        for keys in (("width", "height"), ("fx", "fy"), ("cx", "cy")):
            row = self.row(content)
            for key in keys:
                self.field(row, key, self.intrinsics[key], compact=True)
        self.section(content, "Allowed depth (mm)")
        row = self.row(content)
        for label, limit in zip(("Near", "Far"), self.depth_limits):
            self.field(row, label, limit, compact=True)
        self.button(self.row(content), "Done", window.destroy, primary=True)

    def load_cloud(self):
        if self.future is not None:
            return
        unit = self.cloud_unit.get()
        if unit not in ("m", "mm"):
            self.error("Choose the point-cloud file unit before importing")
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=[("Point cloud", ("*.pcd", "*.ply"))])
        if path:
            self.worker(partial(import_scene, path, unit, self.cloud_transform),
                        partial(self.show_scene, title=Path(path).name), "Reading point cloud")

    def load_cloud_transform(self):
        if self.future is not None:
            return
        path = filedialog.askopenfilename(parent=self.root, filetypes=MATRIX_FILES)
        if path:
            try:
                self.cloud_transform = read_transform_file(path, "T_B_cloud")
            except Exception as error:
                self.error(error)
                return
            self.status.set("T_B_cloud loaded for the next point-cloud import")

    def clear_cloud_transform(self):
        self.cloud_transform = None
        self.status.set("Next point cloud will be read in workcell B")

    def show_scene(self, scene, *, title):
        self.tray_z.set("")
        self.cloud.load(scene)
        width, length, height = self.cloud.bounds[1] - self.cloud.bounds[0]
        self.scene_size.set(f"Scene XYZ span: {width:.4g} × {length:.4g} × {height:.4g} mm")
        self._invalidate()
        if scene.rgb is not None:
            self.show_image((scene.rgb, title))
        self.show_orbit()
        self.status.set(f"{title}  /  {len(scene.xyz_mm):,} points")

    def capture_scene(self):
        if self.future is not None or self.robot is None:
            return
        try:
            serial = self.camera_serial()
        except ValueError as error:
            self.error(error)
            return

        def accept(scene):
            if self.serial.get().strip() != serial:
                self.status.set("Camera changed during capture. Capture the workcell again.")
                return
            self.show_scene(scene, title="Live workcell")

        self._clear_scene()
        self.worker(partial(capture_scene, self.robot, serial),
                    accept, "Capturing workcell point cloud")

    def save_cloud(self):
        scene = self.cloud.scene
        if scene is None:
            self.error("Capture the workcell first")
            return
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".ply",
                                            initialfile="scene.ply",
                                            filetypes=[("PLY point cloud", "*.ply"), ("NumPy", "*.npz")])
        if path:
            try:
                if Path(path).suffix.lower() == ".npz":
                    np.savez_compressed(path, xyz_B_mm=scene.xyz_mm, rgb=scene.colors)
                else:
                    write_ply(path, scene.xyz_mm, scene.colors)
                self.status.set(f"Point cloud saved  /  {Path(path).name}")
            except OSError as error:
                self.error(error)

    def _camera_changed(self):
        if self.cloud.scene is not None and self.cloud.scene.camera is not None:
            self._clear_scene()

    def _clear_scene(self):
        self.cloud.clear()
        self.scene_size.set("")
        self._invalidate()

    def select_tool(self, tool, axis, *, new_box=False):
        self.views.select(self.cloud_tab)
        if self.cloud.scene is None:
            self.status.set("Import or capture a point cloud first")
            return
        self.cloud.view(axis)
        self.cloud.tool(tool, new_box=new_box)

    def select_box(self, region):
        self.select_tool(region, 1, new_box=getattr(self.cloud, region) is None)

    def redraw_box(self):
        region = self.cloud.mode
        if region not in ("food", "tray"):
            self.status.set("Select Food box or Tray box first")
            return
        self.select_tool(region, 1, new_box=True)

    def show_orbit(self):
        self.views.select(self.cloud_tab)
        self.cloud.view(None)

    def fit_scene_view(self):
        self.views.select(self.cloud_tab)
        self.cloud.reset_view()

    def edit_sampling(self):
        if self.sampling_window is not None and self.sampling_window.winfo_exists():
            self.sampling_window.lift()
            return
        window = self.sampling_window = tk.Toplevel(self.root, bg=sim_ui.BACKGROUND)
        window.title("Sampling options")
        window.transient(self.root)
        content = ttk.Frame(window, padding=16)
        content.pack(fill="both", expand=True)
        for key, label in SAMPLING_FIELDS.items():
            self.field(content, label, self.sampling_fields[key])
        self.note(content, "Leave blank to use the tray bounds and the planner configuration defaults.")
        self.button(self.row(content), "Done", window.destroy, primary=True)

    def sampling_options(self):
        overrides = {}
        for key, variable in self.sampling_fields.items():
            text = variable.get().strip()
            if not text:
                continue
            if key in ("x_B", "y_B"):
                try:
                    overrides[key] = self.vector(text, 2)
                except ValueError as error:
                    raise ValueError(f"{SAMPLING_FIELDS[key]} needs two finite numbers") from error
            else:
                convert = int if key == "max_attempts_per_height" else float
                overrides[key] = entered_number(text, SAMPLING_FIELDS[key], convert)
        return overrides

    def entered_layers(self):
        if not self.layer_rows:
            raise ValueError("Add at least one sampling layer")
        layers = []
        heights = set()
        for i, (_, height_field, count_field) in enumerate(self.layer_rows, 1):
            height = entered_number(height_field.get(), f"layer {i} Height (mm)")
            count = entered_number(count_field.get(), f"layer {i} Photos", int)
            if height <= 0 or count < 1:
                raise ValueError(f"Layer {i}: Height and Photos must be positive")
            if height in heights:
                raise ValueError(f"Layer {i}: Height duplicates an earlier layer")
            heights.add(height)
            layers.append((height, count))
        return layers

    def roi_changed(self, region):
        if region == "tray_z":
            self.tray_z.set(f"{self.cloud.tray_z:.2f}")
        else:
            self._invalidate()

    def tray_height_changed(self, *_):
        try:
            height = float(self.tray_z.get())
        except ValueError:
            height = float("nan")
        self.cloud.set_tray_height(height if np.isfinite(height) else None)
        self._invalidate()
        self.cloud.draw()

    def _invalidate(self):
        self.plan = None
        self.plan_status.set("Generate poses after setting both regions and the sampling layers.")
        if hasattr(self, "targets"):
            self.targets.delete(0, "end")
        if hasattr(self, "cloud"):
            self.cloud.clear_poses()
        if hasattr(self, "stop_button"):
            self.refresh()

    def planning_tray_height(self):
        try:
            return entered_number(self.tray_z.get(), "Tray surface Z (mm)")
        except ValueError as error:
            message = f"{error}. Use Scene → Pick tray Z or edit the tray height."
            self.steps.select(self.scene_step)
            self.select_tool("height", 2)
            self.plan_status.set(message)
            self.error(message)
            self.root.after_idle(self.tray_height_entry.focus_set)
            return None

    def plan_views(self):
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
            result = make_plan(scene, self.cloud.food, self.cloud.tray, tray_z, layers,
                               intrinsics=self.entered_intrinsics(), sampling=self.sampling_options(),
                               depth_range=self.entered_depth_range())
            raw, points, achieved = result
            self.plan = (raw, points, [count for _, count in layers]) if points else None
            self.plan_status.set(plan_summary(layers, achieved, self.cloud.tray))
            self.render_pose_list()
            self.cloud.set_poses(points, raw["camera"]["rgb"])
            self.show_orbit()
            self.refresh()
        except Exception as error:
            self.plan_status.set(str(error))
            self.error(error)

    def render_pose_list(self):
        self.targets.delete(0, "end")
        if self.plan is None:
            return
        settings = self.robot.settings if self.robot else None
        for point in self.plan[1]:
            pose = matrix_to_euler_pose(settings.tcp_target(point), axes=settings.axes,
                                        length_unit="mm", angle_unit="deg") if settings else point.pose
            self.targets.insert("end", f"{point.id}   " + "  ".join(f"{v:7.1f}" for v in pose))

    def highlight_pose(self, _event):
        selection = self.targets.curselection()
        self.cloud.highlight(selection[0] if selection else None)

    def publish(self, name, value):
        self.events.put((name, value))

    def run(self):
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
        if not messagebox.askokcancel("Start physical capture",
                                      f"Run {len(points)} of {sum(counts)} requested poses?\n"
                                      "Confirm the start pose, reachability and paths on the controller.",
                                      parent=self.root):
            return
        self.views.select(self.image_tab)
        self.worker(partial(_collect, self.robot, serial, output, self.cloud.scene, raw,
                            points, counts, self.publish, self.cancel),
                    lambda arrivals: self.status.set(f"Saved {len(arrivals)} views  /  {output}"),
                    "Acquiring RGB-D images")

    def request_stop(self):
        self.cancel.set()
        self.status.set("Stop requested")

    def close(self):
        if self.future is not None or self.feedback is not None:
            self.request_stop()
            self.closing = True
            return
        self.finish_close()

    def finish_close(self):
        if self.connection is not None:
            self.connection.__exit__(None, None, None)
        self.executor.shutdown(wait=False)
        self.model_view.close()
        if self.world is not None:
            self.world.close()
        self.root.destroy()


def main():
    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise SystemExit(f"Viewpoint Workstation requires a Tk desktop display: {error}") from error
    Workstation(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
