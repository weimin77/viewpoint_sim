"""Build the workstation window and its Tk form controls."""

from __future__ import annotations

import tkinter as tk
from functools import partial
from tkinter import ttk
from typing import TYPE_CHECKING

from .. import widgets as sim_ui
from .cloud_view import CloudView

if TYPE_CHECKING:
    from collections.abc import Callable

    from .app import Workstation


def build_layout(app: Workstation) -> None:
    frame = ttk.Frame(app.root, padding=(20, 16))
    frame.pack(fill="both", expand=True)
    header = ttk.Frame(frame)
    header.pack(fill="x", pady=(0, 14))
    ttk.Label(header, text="Viewpoint Workstation", style="Heading.TLabel").pack(side="left")
    app.save_button = button(header, "Save settings", app.save_settings)
    app.save_button.pack(side="right", padx=(12, 0))
    ttk.Label(header, textvariable=app.status, style="Muted.TLabel", wraplength=335).pack(side="right")
    app.body = ttk.Panedwindow(frame, orient="horizontal")
    app.body.pack(fill="both", expand=True)
    left, right = ttk.Frame(app.body, width=490), ttk.Frame(app.body, width=740)
    app.body.add(left, weight=0)
    app.body.add(right, weight=1)
    app.steps = ttk.Notebook(left)
    app.steps.pack(fill="both", expand=True, padx=(0, 10))
    app.views = ttk.Notebook(right)
    app.views.pack(fill="both", expand=True)

    setup = tab(app.steps, "Settings", scrollable=True)
    roi = tab(app.steps, "Scene", scrollable=True)
    tabs: Callable[[], tuple[str, ...]] = app.steps.tabs
    app.scene_step = tabs()[-1]
    capture = tab(app.steps, "Plan & Capture")
    app.robot_tab = tab(app.views, "Robot")
    app.cloud_tab = tab(app.views, "Point Cloud")
    app.image_tab = tab(app.views, "Camera")

    app.model_view = sim_ui.SceneViewport(app.robot_tab, tk, ttk, title="Pro 630 Joint Feedback")
    app.model_view.frame.pack(fill="both", expand=True)
    app.model_view.image.configure(
        text="Connect the robot to display joint feedback", fg=sim_ui.TEXT, font="TkDefaultFont"
    )
    app.cloud = CloudView(app.cloud_tab, app.roi_changed, app.error)
    app.cloud.pack(fill="both", expand=True)
    app.camera_view = sim_ui.CameraPreview(app.image_tab, tk, ttk)
    app.camera_view.frame.pack(fill="both", expand=True)
    app.camera_view.image.configure(fg=sim_ui.TEXT, font="TkDefaultFont")

    build_settings(app, setup)
    build_scene(app, roi)
    build_capture(app, capture)


def build_settings(app: Workstation, setup: tk.Misc) -> None:
    section(setup, "Robot")
    app.host_entry = field(setup, "RoboFlow host", app.host)
    row = form_row(setup)
    app.speed_entry = field(row, "Speed", app.speed, compact=True)
    app.axes_entry = field(row, "Euler sequence", app.axes, compact=True)
    row = form_row(setup)
    app.link_button = button(row, "Connect", app.toggle_robot, primary=True)
    app.robot_details_button = button(row, "Robot options", app.edit_robot_options)

    section(setup, "Camera")
    field(setup, "RealSense serial number", app.serial)
    row = form_row(setup)
    button(row, "Read camera", app.detect_camera)
    button(row, "Camera options", app.edit_camera_options)
    row = form_row(setup)
    button(row, "Import T_FC", app.load_hand_eye)
    unit_picker(row, app.matrix_unit)

    section(setup, "TCP positioning")
    field(setup, "X Y Z RX RY RZ   /   mm, deg", app.tcp)
    row = form_row(setup)
    motion_button(app, row, "Read TCP", app.read_tcp)
    motion_button(app, row, "Move to TCP", app.move_tcp)


def build_scene(app: Workstation, roi: tk.Misc) -> None:
    section(roi, "Scene")
    row = form_row(roi)
    button(row, "Import PCD / PLY", app.load_cloud, primary=True)
    unit_picker(row, app.cloud_unit, placeholder=True)
    ttk.Label(roi, textvariable=app.scene_size, style="Muted.TLabel").pack(anchor="w")
    row = form_row(roi)
    button(row, "Set cloud transform", app.load_cloud_transform)
    button(row, "Clear transform", app.clear_cloud_transform)
    row = form_row(roi)
    motion_button(app, row, "Capture workcell", app.capture_scene)
    button(row, "Save point cloud", app.save_cloud)
    app.capture_cloud_button = button(form_row(roi), "Preview point cloud", app.preview_cloud)
    note(roi, "Use workcell B XYZ, or load T_B_cloud before importing. Workcell +Z points up.")
    section(roi, "Select regions in the point cloud")
    row = form_row(roi)
    button(row, "Food box", partial(app.select_box, "food"))
    button(row, "Tray box", partial(app.select_box, "tray"))
    button(row, "Redraw box", app.redraw_box)
    row = form_row(roi)
    button(row, "Top XY", partial(app.show_cloud_axis, 1))
    button(row, "Side XZ", partial(app.show_cloud_axis, 2))
    app.pick_tray_button = button(row, "Pick tray Z", partial(app.select_tool, "height", 2))
    row = form_row(roi)
    button(row, "3D view", app.show_orbit)
    button(row, "Fit view", app.fit_scene_view)
    app.tray_height_entry = field(roi, "Tray surface Z in workcell B (mm)", app.tray_z)
    app.tray_height_entry.configure(state="disabled")
    note(
        roi,
        "Choose Food box or Tray box to edit that region. Drag square handles "
        "to resize it or the center handle to move it.",
    )


def build_capture(app: Workstation, capture: tk.Misc) -> None:
    section(capture, "Sampling layers")
    note(capture, "Heights are measured above the tray surface.")
    table = form_row(capture)
    ttk.Label(table, text="Height (mm)        Photos").pack(anchor="w")
    table = form_row(capture)
    canvas = tk.Canvas(table, bg=sim_ui.BACKGROUND, height=128, highlightthickness=0)
    scroll = ttk.Scrollbar(table, orient="vertical", command=canvas.yview)
    canvas.configure(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y")
    canvas.pack(side="left", fill="both", expand=True)
    app.layers = ttk.Frame(canvas)
    canvas.create_window(0, 0, window=app.layers, anchor="nw")
    app.layers.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
    for height, count in app.initial_layers:
        app.add_layer(height, count)
    row = form_row(capture)
    button(row, "Add layer", app.add_layer)
    button(row, "Remove last", app.remove_layer)
    button(row, "Sampling options", app.edit_sampling)
    field(capture, "New output directory", app.output)
    row = form_row(capture)
    button(row, "Generate poses", app.plan_views)
    app.run_button = motion_button(app, row, "Run capture", app.run, primary=True)
    app.stop_button = button(row, "Stop", app.request_stop, style="Stop.TButton")
    ttk.Label(capture, textvariable=app.plan_status, wraplength=400).pack(anchor="w", pady=8)
    results = ttk.Frame(capture)
    results.pack(fill="both", expand=True)
    results.rowconfigure(0, weight=1)
    results.columnconfigure(0, weight=1)
    app.targets = tk.Listbox(
        results,
        bg=sim_ui.VIEWPORT,
        fg=sim_ui.TEXT,
        selectbackground="#324967",
        selectforeground="#FFFFFF",
        relief="flat",
        font="TkFixedFont",
        width=1,
        height=5,
    )
    app.targets.grid(row=0, column=0, sticky="nsew")
    vertical = ttk.Scrollbar(results, orient="vertical", command=app.targets.yview)
    horizontal = ttk.Scrollbar(results, orient="horizontal", command=app.targets.xview)
    vertical.grid(row=0, column=1, sticky="ns")
    horizontal.grid(row=1, column=0, sticky="ew")
    app.targets.configure(yscrollcommand=vertical.set, xscrollcommand=horizontal.set)
    app.targets.bind("<<ListboxSelect>>", app.highlight_pose)


def tab(notebook: ttk.Notebook, name: str, *, scrollable: bool = False) -> ttk.Frame:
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


def form_row(parent: tk.Misc) -> ttk.Frame:
    row = ttk.Frame(parent)
    row.pack(fill="x", pady=(3, 4))
    return row


def section(parent: tk.Misc, text: str) -> None:
    ttk.Label(parent, text=text, style="Section.TLabel").pack(anchor="w", pady=(9, 4))


def note(parent: tk.Misc, text: str) -> None:
    ttk.Label(parent, text=text, style="Muted.TLabel", wraplength=365).pack(anchor="w", pady=(3, 6))


def unit_picker(parent: tk.Misc, variable: tk.StringVar, *, placeholder: bool = False) -> None:
    if placeholder and not variable.get():
        variable.set("File unit")
    ttk.Combobox(
        parent, values=("mm", "m"), textvariable=variable, width=9 if placeholder else 5, state="readonly"
    ).pack(side="left", padx=4)


def field(parent: tk.Misc, label: str, value: tk.StringVar, *, compact: bool = False) -> ttk.Entry:
    frame = ttk.Frame(parent)
    frame.pack(side="left" if compact else "top", fill="x", padx=(0, 5), pady=(0, 5))
    ttk.Label(frame, text=label, style="Muted.TLabel").pack(anchor="w", pady=(0, 3))
    entry = ttk.Entry(frame, textvariable=value, width=9 if compact else 30, style="Studio.TEntry")
    entry.pack(fill="x")
    return entry


def button(
    row: tk.Misc, text: str, command: Callable[[], object], *, primary: bool = False, style: str | None = None
) -> ttk.Button:
    button = ttk.Button(
        row, text=text, command=command, style=style or ("Primary.TButton" if primary else "Secondary.TButton")
    )
    button.pack(side="left", padx=(0, 5))
    return button


def motion_button(
    app: Workstation, parent: tk.Misc, text: str, command: Callable[[], object], *, primary: bool = False
) -> ttk.Button:
    widget = button(parent, text, command, primary=primary)
    app.motion_controls.append(widget)
    return widget
