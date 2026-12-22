"""Single-window MuJoCo acquisition, playback and camera preview."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
from typing import TYPE_CHECKING

from PIL import Image

from ..providers import service
from .widgets import (
    ACCENT,
    BACKGROUND,
    ERROR,
    MUTED,
    CameraPreview,
    SceneViewport,
    _card,
    _configure_theme,
)

if TYPE_CHECKING:
    import tkinter as tk
    from collections.abc import Callable
    from types import ModuleType

    import numpy as np
    from numpy.typing import NDArray

    FloatArray = NDArray[np.float64]
    from typing import Any

    Record = dict[str, Any]


class JobCancelled(KeyboardInterrupt):
    """Unwind a desktop job when its windows are closed or Stop is pressed."""


class SimulationDesktop:
    def __init__(
        self,
        root: tk.Tk,
        tk: ModuleType,
        ttk: ModuleType,
        filedialog: ModuleType,
        *,
        config: str | Path | None,
        result: str | Path,
        speed: float,
    ) -> None:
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
        ttk.Label(heading, text="myCobot Pro 630", style="Muted.TLabel").pack(anchor="w", pady=(3, 0))
        buttons = ttk.Frame(header, style="Studio.TFrame")
        buttons.pack(side="right")
        self.run_button = ttk.Button(buttons, text="Run capture", style="Primary.TButton", command=self.start_capture)
        self.replay_button = ttk.Button(buttons, text="Replay", style="Secondary.TButton", command=self.start_replay)
        self.stop_button = ttk.Button(buttons, text="Stop", style="Stop.TButton", command=self.stop, state="disabled")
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
        ttk.Label(
            fields,
            text="Blank fields use the default config and a new output folder.",
            style="CardHint.TLabel",
            wraplength=290,
        ).pack(anchor="w")

        footer = ttk.Frame(shell, style="Studio.TFrame")
        footer.grid(row=2, column=0, sticky="ew", pady=(12, 0))
        self.status_indicator = tk.Canvas(footer, width=10, height=10, bg=BACKGROUND, highlightthickness=0)
        self.status_indicator.pack(side="left", padx=(1, 8))
        self.status_dot = self.status_indicator.create_oval(1, 1, 9, 9, fill=ACCENT, outline="")
        status_label = ttk.Label(footer, textvariable=self.status, style="Muted.TLabel")
        status_label.pack(side="left", fill="x", expand=True)
        footer.bind("<Configure>", lambda event: status_label.configure(wraplength=max(100, event.width - 24)))

    def _set_status(self, message: str, color: str = ACCENT) -> None:
        self.status.set(message)
        self.status_indicator.itemconfigure(self.status_dot, fill=color)

    def choose_config(self) -> None:
        path = self.dialog.askopenfilename(parent=self.root, filetypes=[("JSON", "*.json")])
        if path:
            self.config.set(path)
            if not self.busy:
                self.render_home()

    def choose_directory(self, variable: tk.StringVar) -> None:
        path = self.dialog.askdirectory(parent=self.root, mustexist=False)
        if path:
            variable.set(path)

    def stop(self) -> None:
        self.stopped = True
        self._set_status("Stopping...", MUTED)

    def close(self) -> None:
        if self.busy:
            self.closing = True
            self.stop()
        else:
            self.scene.close()
            self.root.destroy()

    def poll(self) -> None:
        # MuJoCo and Tk stay on the main thread. Pump events between samples
        # and during visual motion so buttons can cancel the active job.
        self.root.update()
        if self.stopped:
            raise JobCancelled()

    def _perform(self, operation: Callable[[], str], status: str) -> None:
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

    def render_home(self) -> None:
        load_config = service("simulation").load_config
        World = service("simulation").World

        try:
            cfg = load_config(self.config.get().strip() or None)
            with World(cfg, gui=True, viewer_factory=self.scene.attach):
                pass
            self._set_status("Ready")
        except Exception as exc:
            self._set_status(f"Unable to display workcell - {exc}", ERROR)

    def start_capture(self) -> None:
        config = self.config.get().strip() or None
        output = self.output.get().strip()
        folder = Path(output) if output else Path("outputs") / datetime.now().strftime("desktop_%Y%m%d_%H%M%S_%f")

        def acquire() -> str:
            load_config = service("simulation").load_config
            run = service("simulation").run
            World = service("simulation").World

            with World(load_config(config), gui=True, speed=self.speed, viewer_factory=self.scene.attach) as world:

                def display(record: Record, rgb: FloatArray) -> None:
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

    def start_replay(self) -> None:
        replay = service("simulation").replay

        result = self.result.get().strip()
        if not result:
            self._set_status("Choose a replay folder containing captured views.", MUTED)
            return
        folder = Path(result)

        def play() -> str:
            def display(view: Record) -> None:
                with Image.open(folder / view["id"] / "rgb.png") as image:
                    self.preview.show(image, f"Replay - {view['id']}")
                self.scene.sync(force=True)
                self._set_status(f"Replaying - {view['id']}")
                self.poll()

            replay(
                folder,
                gui=True,
                speed=self.speed,
                controls=False,
                poll=self.poll,
                on_view=display,
                hold_open=False,
                viewer_factory=self.scene.attach,
            )
            return f"Replay finished - {folder}"

        self._perform(play, f"Replaying - {folder}")


def launch(*, config: str | Path | None = None, result: str | Path = "outputs/demo", speed: float = 4.0) -> int:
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
