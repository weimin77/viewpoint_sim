"""Shared Tk styles and views for showing a MuJoCo scene and captured images."""

from __future__ import annotations

from time import monotonic
from typing import TYPE_CHECKING

from PIL import Image, ImageOps

if TYPE_CHECKING:
    import tkinter as tk
    from types import ModuleType
    from typing import Self

    import mujoco

    from ..contracts import SimulationWorld

BACKGROUND = "#0C121C"
SURFACE = "#151F2E"
VIEWPORT = "#080E17"
FIELD = "#101927"
BORDER = "#29394D"
TEXT = "#EAF2FB"
MUTED = "#A6B7CD"
ACCENT = "#63DEB4"
ERROR = "#FFAAA9"


def _configure_theme(root: tk.Tk, ttk: ModuleType, *, font_size: int = 10) -> str:
    from tkinter import font as tkfont

    style = ttk.Style(root)
    style.theme_use("clam")
    families = {name.casefold(): name for name in tkfont.families(root)}
    family = next(
        (
            families[name.casefold()]
            for name in ("Inter", "Segoe UI", "Ubuntu Sans", "DejaVu Sans", "Liberation Sans", "Arial")
            if name.casefold() in families
        ),
        tkfont.nametofont("TkDefaultFont", root=root).actual("family"),
    )
    root.configure(bg=BACKGROUND)
    body_font = (family, font_size)
    style.configure(".", font=body_font, background=BACKGROUND, foreground=TEXT)
    style.configure("Studio.TFrame", background=BACKGROUND)
    style.configure("Card.TFrame", background=SURFACE)
    style.configure("Heading.TLabel", font=(family, font_size + 10, "bold"), foreground=TEXT)
    style.configure("Section.TLabel", font=(family, font_size + 1, "bold"), foreground=TEXT)
    style.configure("CardTitle.TLabel", background=SURFACE, foreground=TEXT, font=(family, font_size + 2, "bold"))
    style.configure("CardText.TLabel", background=SURFACE, foreground=TEXT, font=body_font)
    style.configure("CardHint.TLabel", background=SURFACE, foreground=MUTED, font=(family, max(9, font_size - 1)))
    style.configure("Muted.TLabel", foreground=MUTED, font=body_font)
    style.configure("TNotebook", background=BACKGROUND, bordercolor=BORDER, lightcolor=BACKGROUND, darkcolor=BACKGROUND)
    style.configure(
        "TNotebook.Tab",
        background="#223146",
        foreground=TEXT,
        font=(family, font_size, "bold"),
        padding=(10, 9),
        bordercolor=BORDER,
        lightcolor=BORDER,
        darkcolor=BORDER,
    )
    style.map(
        "TNotebook.Tab",
        background=[("selected", "#324967"), ("active", "#2B405B")],
        foreground=[("selected", "#FFFFFF"), ("active", "#FFFFFF")],
    )

    # Tk's file dialogs use the default entry style and read icon colors from Treeview.
    style.configure("Treeview", background=FIELD, fieldbackground=FIELD, foreground=TEXT)
    style.configure(
        "TEntry",
        fieldbackground=FIELD,
        foreground=TEXT,
        insertcolor=TEXT,
        selectbackground="#324967",
        selectforeground="#FFFFFF",
    )
    style.configure(
        "Studio.TEntry",
        fieldbackground=FIELD,
        foreground=TEXT,
        insertcolor=TEXT,
        bordercolor=BORDER,
        lightcolor=FIELD,
        darkcolor=FIELD,
        padding=(9, 7),
    )
    style.map("Studio.TEntry", bordercolor=[("focus", ACCENT)])
    for name, background, foreground, hover, pressed in (
        ("Primary", ACCENT, "#092219", "#8BF2CD", "#40BC94"),
        ("Secondary", "#243349", TEXT, "#31445F", "#1F2C3E"),
        ("Stop", "#382B39", ERROR, "#513745", "#402D39"),
    ):
        button = name + ".TButton"
        style.configure(
            button,
            background=background,
            foreground=foreground,
            bordercolor=background,
            lightcolor=background,
            darkcolor=background,
            font=body_font,
            focuscolor=foreground,
            padding=(12, 8),
            relief="flat",
        )
        colors = [("disabled", "#1D2939"), ("pressed", pressed), ("active", hover)]
        style.map(
            button,
            background=colors,
            bordercolor=colors,
            lightcolor=colors,
            darkcolor=colors,
            foreground=[("disabled", "#ABBBD1")],
        )
    return family


def _card(parent: tk.Misc, tk: ModuleType, ttk: ModuleType, title: str) -> tuple[tk.Frame, tk.Frame]:
    border = tk.Frame(parent, bg=BORDER, padx=1, pady=1)
    content = ttk.Frame(border, style="Card.TFrame", padding=12)
    content.pack(fill="both", expand=True)
    ttk.Label(content, text=title, style="CardTitle.TLabel").pack(anchor="w", pady=(0, 10))
    return border, content


def _show_image(label: tk.Label, frame: Image.Image) -> None:
    from PIL import ImageTk

    size = max(1, label.winfo_width()), max(1, label.winfo_height())
    fitted = ImageOps.contain(frame, size, Image.Resampling.BILINEAR)
    photo = ImageTk.PhotoImage(fitted, master=label)
    label.configure(image=photo, text="")
    label.__dict__["photo"] = photo


class SceneViewport:
    model: mujoco.MjModel | None
    data: mujoco.MjData | None
    """Present MuJoCo's renderer through the viewer interface used by World."""

    def __init__(self, parent: tk.Misc, tk: ModuleType, ttk: ModuleType, *, title: str = "MuJoCo Workcell") -> None:
        self.frame, content = _card(parent, tk, ttk, title)
        ttk.Label(
            content, text="Drag to orbit   /   Right-drag to pan   /   Scroll to zoom", style="CardHint.TLabel"
        ).pack(side="bottom", anchor="w", pady=(10, 0))
        viewport = tk.Frame(content, width=640, height=400, bg=VIEWPORT)
        viewport.pack(fill="both", expand=True)
        viewport.pack_propagate(False)
        self.image = tk.Label(viewport, bg=VIEWPORT, fg=MUTED, text="Loading workcell...", borderwidth=0)
        self.image.pack(fill="both", expand=True)
        self.renderer: mujoco.Renderer | None = None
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

    def attach(self, world: SimulationWorld) -> Self:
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

    def is_running(self) -> bool:
        return self.renderer is not None

    def sync(self, *, force: bool = False) -> None:
        if self.renderer is None:
            return
        now = monotonic()
        if not force and now - self.last_render < 1 / 30:
            return
        if self.data is None:
            return
        self.renderer.update_scene(self.data, camera=self.cam, scene_option=self.opt)
        _show_image(self.image, Image.fromarray(self.renderer.render()))
        self.last_render = now

    def _set_pointer(self, event: tk.Event[tk.Misc]) -> None:
        self.pointer = event.x, event.y

    def _drag(self, event: tk.Event[tk.Misc], *, pan: bool) -> None:
        if self.renderer is None:
            return
        x, y = self.pointer
        self._set_pointer(event)
        height = max(1, self.image.winfo_height())
        mouse = self.mujoco.mjtMouse
        action = mouse.mjMOUSE_MOVE_V if pan else mouse.mjMOUSE_ROTATE_V
        self._move_camera(action, (event.x - x) / height, (event.y - y) / height)

    def _zoom(self, steps: float) -> None:
        if self.is_running():
            self._move_camera(self.mujoco.mjtMouse.mjMOUSE_ZOOM, 0, 0.05 * steps)

    def _move_camera(self, action: mujoco.mjtMouse, dx: float, dy: float) -> None:
        if self.renderer is None:
            return
        if self.model is None:
            return
        self.mujoco.mjv_moveCamera(self.model, action, dx, dy, self.renderer.scene, self.cam)
        self.sync(force=True)

    def close(self) -> None:
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
        self.model = self.data = None


class CameraPreview:
    def __init__(self, parent: tk.Misc, tk: ModuleType, ttk: ModuleType) -> None:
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

    def clear(self) -> None:
        self.frame_rgb: Image.Image | None = None
        self.image.configure(image="", text="Run capture or replay to see an image.")
        self.caption.configure(text="Wrist camera RGB")
        self.image.photo = None

    def show(self, image: Image.Image, caption: str) -> None:
        self.frame_rgb = image.copy()
        _show_image(self.image, self.frame_rgb)
        self.caption.configure(text=caption)

    def _resize(self, _event: tk.Event[tk.Misc]) -> None:
        if self.frame_rgb is not None:
            _show_image(self.image, self.frame_rgb)
