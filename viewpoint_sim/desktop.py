"""Single-window MuJoCo acquisition, playback and camera preview."""

from datetime import datetime
from pathlib import Path
from time import monotonic

from PIL import Image, ImageOps


BACKGROUND = "#0C121C"
SURFACE = "#151F2E"
VIEWPORT = "#080E17"
FIELD = "#101927"
BORDER = "#29394D"
TEXT = "#EAF2FB"
MUTED = "#A6B7CD"
ACCENT = "#63DEB4"
ERROR = "#FFAAA9"


def _configure_theme(root, ttk, *, font_size=10):
    from tkinter import font as tkfont

    style = ttk.Style(root)
    style.theme_use("clam")
    families = {name.casefold(): name for name in tkfont.families(root)}
    family = next((families[name.casefold()] for name in
                   ("Inter", "Segoe UI", "Ubuntu Sans", "DejaVu Sans", "Liberation Sans", "Arial")
                   if name.casefold() in families),
                  tkfont.nametofont("TkDefaultFont", root=root).actual("family"))
    root.configure(bg=BACKGROUND)
    body_font = (family, font_size)
    style.configure(".", font=body_font, background=BACKGROUND, foreground=TEXT)
    style.configure("Studio.TFrame", background=BACKGROUND)
    style.configure("Card.TFrame", background=SURFACE)
    style.configure("Heading.TLabel", font=(family, font_size + 10, "bold"), foreground=TEXT)
    style.configure("Section.TLabel", font=(family, font_size + 1, "bold"), foreground=TEXT)
    style.configure("CardTitle.TLabel", background=SURFACE, foreground=TEXT,
                    font=(family, font_size + 2, "bold"))
    style.configure("CardText.TLabel", background=SURFACE, foreground=TEXT, font=body_font)
    style.configure("CardHint.TLabel", background=SURFACE, foreground=MUTED,
                    font=(family, max(9, font_size - 1)))
    style.configure("Muted.TLabel", foreground=MUTED, font=body_font)
    style.configure("TNotebook", background=BACKGROUND, bordercolor=BORDER,
                    lightcolor=BACKGROUND, darkcolor=BACKGROUND)
    style.configure("TNotebook.Tab", background="#223146", foreground=TEXT,
                    font=(family, font_size, "bold"), padding=(10, 9),
                    bordercolor=BORDER, lightcolor=BORDER, darkcolor=BORDER)
    style.map("TNotebook.Tab",
              background=[("selected", "#324967"), ("active", "#2B405B")],
              foreground=[("selected", "#FFFFFF"), ("active", "#FFFFFF")])

    # Tk's file dialogs use the default entry style and read icon colors from Treeview.
    style.configure("Treeview", background=FIELD, fieldbackground=FIELD, foreground=TEXT)
    style.configure("TEntry", fieldbackground=FIELD, foreground=TEXT, insertcolor=TEXT,
                    selectbackground="#324967", selectforeground="#FFFFFF")
    style.configure("Studio.TEntry", fieldbackground=FIELD, foreground=TEXT,
                    insertcolor=TEXT, bordercolor=BORDER, lightcolor=FIELD,
                    darkcolor=FIELD, padding=(9, 7))
    style.map("Studio.TEntry", bordercolor=[("focus", ACCENT)])
    for name, background, foreground, hover, pressed in (
        ("Primary", ACCENT, "#092219", "#8BF2CD", "#40BC94"),
        ("Secondary", "#243349", TEXT, "#31445F", "#1F2C3E"),
        ("Stop", "#382B39", ERROR, "#513745", "#402D39"),
    ):
        button = name + ".TButton"
        style.configure(button, background=background, foreground=foreground,
                        bordercolor=background, lightcolor=background, darkcolor=background,
                        font=body_font, focuscolor=foreground, padding=(12, 8), relief="flat")
        colors = [("disabled", "#1D2939"), ("pressed", pressed), ("active", hover)]
        style.map(button, background=colors, bordercolor=colors, lightcolor=colors,
                  darkcolor=colors, foreground=[("disabled", "#ABBBD1")])
    return family


def _card(parent, tk, ttk, title):
    border = tk.Frame(parent, bg=BORDER, padx=1, pady=1)
    content = ttk.Frame(border, style="Card.TFrame", padding=12)
    content.pack(fill="both", expand=True)
    ttk.Label(content, text=title, style="CardTitle.TLabel").pack(
        anchor="w", pady=(0, 10)
    )
    return border, content


class JobCancelled(KeyboardInterrupt):
    """Unwind a desktop job when its windows are closed or Stop is pressed."""


def _show_image(label, frame):
    from PIL import ImageTk

    size = max(1, label.winfo_width()), max(1, label.winfo_height())
    fitted = ImageOps.contain(frame, size, Image.Resampling.BILINEAR)
    photo = ImageTk.PhotoImage(fitted, master=label)
    label.configure(image=photo, text="")
    label.photo = photo


class SceneViewport:
    """Present MuJoCo's renderer through the viewer interface used by World."""

    def __init__(self, parent, tk, ttk, *, title="MuJoCo Workcell"):
        self.frame, content = _card(parent, tk, ttk, title)
        ttk.Label(content, text="Drag to orbit   /   Right-drag to pan   /   Scroll to zoom",
                  style="CardHint.TLabel").pack(side="bottom", anchor="w", pady=(10, 0))
        viewport = tk.Frame(content, width=640, height=400, bg=VIEWPORT)
        viewport.pack(fill="both", expand=True)
        viewport.pack_propagate(False)
        self.image = tk.Label(
            viewport, bg=VIEWPORT, fg=MUTED, text="Loading workcell...", borderwidth=0
        )
        self.image.pack(fill="both", expand=True)
        self.renderer = None
        self.model = self.data = None
        self.last_render = float("-inf")
        self.pointer = (0, 0)
        self.image.bind("<Configure>", lambda _event: self.sync(force=True))
        self.image.bind("<ButtonPress-1>", self._set_pointer)
        self.image.bind("<ButtonPress-3>", self._set_pointer)
        self.image.bind("<B1-Motion>", lambda event: self._drag(event, pan=False))
        self.image.bind("<B3-Motion>", lambda event: self._drag(event, pan=True))
        self.image.bind("<MouseWheel>", lambda event: self._zoom(event.delta / 120))
        self.image.bind("<Button-4>", lambda _event: self._zoom(1))
        self.image.bind("<Button-5>", lambda _event: self._zoom(-1))

    def attach(self, world):
        import mujoco

        self.close()
        self.mujoco = mujoco
        self.model = world.model
        self.data = world.data
        self.cam = mujoco.MjvCamera()
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[3:] = 0
        self.renderer = mujoco.Renderer(world.model, width=720, height=480)
        self.last_render = float("-inf")
        return self

    def is_running(self):
        return self.renderer is not None

    def sync(self, *, force=False):
        if not self.is_running():
            return
        now = monotonic()
        if not force and now - self.last_render < 1 / 30:
            return
        self.renderer.update_scene(self.data, camera=self.cam, scene_option=self.opt)
        _show_image(self.image, Image.fromarray(self.renderer.render()))
        self.last_render = now

    def _set_pointer(self, event):
        self.pointer = event.x, event.y

    def _drag(self, event, *, pan):
        if not self.is_running():
            return
        x, y = self.pointer
        self._set_pointer(event)
        height = max(1, self.image.winfo_height())
        mouse = self.mujoco.mjtMouse
        action = mouse.mjMOUSE_MOVE_V if pan else mouse.mjMOUSE_ROTATE_V
        self._move_camera(action, (event.x - x) / height, (event.y - y) / height)

    def _zoom(self, steps):
        if self.is_running():
            self._move_camera(self.mujoco.mjtMouse.mjMOUSE_ZOOM, 0, .05 * steps)

    def _move_camera(self, action, dx, dy):
        self.mujoco.mjv_moveCamera(self.model, action, dx, dy, self.renderer.scene, self.cam)
        self.sync(force=True)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
        self.model = self.data = None


class CameraPreview:
    def __init__(self, parent, tk, ttk):
        self.frame, content = _card(parent, tk, ttk, "Camera Preview")
        self.caption = ttk.Label(content, style="CardHint.TLabel")
        self.caption.pack(side="bottom", fill="x", pady=(10, 0))
        canvas = tk.Frame(content, width=320, height=180, bg=VIEWPORT)
        canvas.pack(fill="both", expand=True)
        canvas.pack_propagate(False)
        self.image = tk.Label(canvas, bg=VIEWPORT, fg=MUTED, wraplength=240, borderwidth=0)
        self.image.pack(fill="both", expand=True)
        self.image.bind("<Configure>", self._resize)
        self.clear()

    def clear(self):
        self.frame_rgb = None
        self.image.configure(image="", text="Run capture or replay to see an image.")
        self.caption.configure(text="Wrist camera RGB")
        self.image.photo = None

    def show(self, image, caption):
        self.frame_rgb = image.copy()
        _show_image(self.image, self.frame_rgb)
        self.caption.configure(text=caption)

    def _resize(self, _event):
        if self.frame_rgb is not None:
            _show_image(self.image, self.frame_rgb)


class SimulationDesktop:
    def __init__(self, root, tk, ttk, filedialog, *, config, result, speed):
        self.root, self.dialog = root, filedialog
        self.speed = speed
        self.busy = self.stopped = self.closing = False
        self.config = tk.StringVar(root, value=config or "")
        self.output = tk.StringVar(root)
        self.result = tk.StringVar(root, value=str(result))
        self.status = tk.StringVar(root, value="Ready")

        root.title("Viewpoint Simulation")
        root.geometry("1160x740")
        root.minsize(860, 600)
        root.protocol("WM_DELETE_WINDOW", self.close)
        _configure_theme(root, ttk)
        shell = ttk.Frame(root, style="Studio.TFrame", padding=(20, 15))
        shell.pack(fill="both", expand=True)
        shell.columnconfigure(0, weight=1)
        shell.rowconfigure(1, weight=1)

        header = ttk.Frame(shell, style="Studio.TFrame")
        header.grid(row=0, column=0, sticky="ew", pady=(0, 16))
        heading = ttk.Frame(header, style="Studio.TFrame")
        heading.pack(side="left")
        ttk.Label(heading, text="Viewpoint Simulation", style="Heading.TLabel").pack(anchor="w")
        ttk.Label(heading, text="myCobot Pro 630", style="Muted.TLabel").pack(
            anchor="w", pady=(3, 0)
        )
        buttons = ttk.Frame(header, style="Studio.TFrame")
        buttons.pack(side="right")
        self.run_button = ttk.Button(
            buttons, text="Run capture", style="Primary.TButton", command=self.start_capture
        )
        self.replay_button = ttk.Button(
            buttons, text="Replay", style="Secondary.TButton", command=self.start_replay
        )
        self.stop_button = ttk.Button(
            buttons, text="Stop", style="Stop.TButton", command=self.stop, state="disabled"
        )
        for button in (self.run_button, self.replay_button, self.stop_button):
            button.pack(side="left", padx=(8, 0))

        content = ttk.Frame(shell, style="Studio.TFrame")
        content.grid(row=1, column=0, sticky="nsew")
        content.columnconfigure(0, weight=3)
        content.columnconfigure(1, weight=1, minsize=340)
        content.rowconfigure(0, weight=1)
        self.scene = SceneViewport(content, tk, ttk)
        self.scene.frame.grid(row=0, column=0, sticky="nsew", padx=(0, 12))

        sidebar = ttk.Frame(content, style="Studio.TFrame")
        sidebar.grid(row=0, column=1, sticky="nsew")
        sidebar.columnconfigure(0, weight=1)
        sidebar.rowconfigure(0, weight=1)
        self.preview = CameraPreview(sidebar, tk, ttk)
        self.preview.frame.grid(row=0, column=0, sticky="nsew")
        paths, fields = _card(sidebar, tk, ttk, "Capture & Replay Paths")
        paths.grid(row=1, column=0, sticky="ew", pady=(12, 0))
        for label, variable, choose in (
            ("Configuration", self.config, self.choose_config),
            ("Capture output", self.output, lambda: self.choose_directory(self.output)),
            ("Replay folder", self.result, lambda: self.choose_directory(self.result)),
        ):
            ttk.Label(fields, text=label, style="CardText.TLabel").pack(anchor="w")
            row = ttk.Frame(fields, style="Card.TFrame")
            row.pack(fill="x", pady=(4, 9))
            ttk.Entry(row, textvariable=variable, style="Studio.TEntry", width=12).pack(
                side="left", fill="x", expand=True, padx=(0, 6)
            )
            ttk.Button(row, text="Browse", style="Secondary.TButton", command=choose).pack(side="right")
        ttk.Label(fields, text="Blank fields use the default config and a new output folder.",
                  style="CardHint.TLabel", wraplength=290).pack(anchor="w")

        footer = ttk.Frame(shell, style="Studio.TFrame")
        footer.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        self.status_indicator = tk.Canvas(footer, width=10, height=10, bg=BACKGROUND,
                                          highlightthickness=0)
        self.status_indicator.pack(side="left", padx=(1, 8))
        self.status_dot = self.status_indicator.create_oval(1, 1, 9, 9, fill=ACCENT, outline="")
        status_label = ttk.Label(footer, textvariable=self.status, style="Muted.TLabel")
        status_label.pack(side="left", fill="x", expand=True)
        footer.bind("<Configure>", lambda event: status_label.configure(
            wraplength=max(100, event.width - 24)
        ))

    def _set_status(self, message, color=ACCENT):
        self.status.set(message)
        self.status_indicator.itemconfigure(self.status_dot, fill=color)

    def choose_config(self):
        path = self.dialog.askopenfilename(parent=self.root, filetypes=[("JSON", "*.json")])
        if path:
            self.config.set(path)
            if not self.busy:
                self.render_home()

    def choose_directory(self, variable):
        path = self.dialog.askdirectory(parent=self.root, mustexist=False)
        if path:
            variable.set(path)

    def stop(self):
        self.stopped = True
        self._set_status("Stopping...", MUTED)

    def close(self):
        if self.busy:
            self.closing = True
            self.stop()
        else:
            self.scene.close()
            self.root.destroy()

    def poll(self):
        # MuJoCo and Tk stay on the main thread. Pump events between samples
        # and during visual motion so buttons can cancel the active job.
        self.root.update()
        if self.stopped:
            raise JobCancelled()

    def _perform(self, operation, status):
        if self.busy:
            return
        self.busy, self.stopped = True, False
        self.run_button.configure(state="disabled")
        self.replay_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.preview.clear()
        self._set_status(status)
        try:
            self.poll()
            self._set_status(operation())
        except JobCancelled:
            self._set_status("Stopped", MUTED)
        except Exception as exc:
            self._set_status(f"Failed - {exc}", ERROR)
        finally:
            self.busy = False
            if self.closing:
                self.scene.close()
                self.root.destroy()
            else:
                self.run_button.configure(state="normal")
                self.replay_button.configure(state="normal")
                self.stop_button.configure(state="disabled")

    def render_home(self):
        from .config import load_config
        from .world import World

        try:
            cfg = load_config(self.config.get().strip() or None)
            with World(cfg, gui=True, viewer_factory=self.scene.attach):
                pass
            self._set_status("Ready")
        except Exception as exc:
            self._set_status(f"Unable to display workcell - {exc}", ERROR)

    def start_capture(self):
        config = self.config.get().strip() or None
        output = self.output.get().strip()
        folder = Path(output) if output else Path("outputs") / datetime.now().strftime(
            "desktop_%Y%m%d_%H%M%S_%f"
        )

        def acquire():
            from .config import load_config
            from .planner import run
            from .world import World

            with World(load_config(config), gui=True, speed=self.speed,
                       viewer_factory=self.scene.attach) as world:
                def display(record, rgb):
                    self.preview.show(Image.fromarray(rgb), f"Captured - {record['id']}")
                    self.scene.sync(force=True)
                    self._set_status(f"Capturing - {record['id']}")
                    self.poll()

                world.frame_hook = self.poll
                summary = run(world, folder, poll=self.poll, on_capture=display)
            self.result.set(str(folder))
            message = "Capture complete" if summary["complete"] else "Capture finished below target"
            return f"{message} - {summary['accepted_total']} views - {folder}"

        self._perform(acquire, f"Capturing - {folder}")

    def start_replay(self):
        from .cli import replay

        result = self.result.get().strip()
        if not result:
            self._set_status("Choose a replay folder containing captured views.", MUTED)
            return
        folder = Path(result)

        def play():
            def display(view):
                with Image.open(folder / view["id"] / "rgb.png") as image:
                    self.preview.show(image, f"Replay - {view['id']}")
                self.scene.sync(force=True)
                self._set_status(f"Replaying - {view['id']}")
                self.poll()

            replay(folder, gui=True, speed=self.speed, controls=False,
                   poll=self.poll, on_view=display, hold_open=False,
                   viewer_factory=self.scene.attach)
            return f"Replay finished - {folder}"

        self._perform(play, f"Replaying - {folder}")


def launch(*, config=None, result="outputs/demo", speed=4.0):
    try:
        import tkinter as tk
        from tkinter import filedialog, ttk
    except ImportError as exc:
        raise RuntimeError("The desktop requires Python with Tkinter support") from exc
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise RuntimeError(f"Unable to open the desktop. Check the graphical session. {exc}") from exc
    desktop = SimulationDesktop(root, tk, ttk, filedialog, config=config, result=result, speed=speed)
    root.after_idle(desktop.render_home)
    root.mainloop()
    return 0
