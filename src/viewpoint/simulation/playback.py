"""Interactive playback controls for the replay window.

MuJoCo's passive viewer has no widget API. ``mujoco.viewer.Handle`` offers only
``cam``/``opt``, scene injection (``user_scn``, ``set_figures``, ``set_images``)
and text overlays (``set_texts``) - there is no way to add a slider or a button,
short of writing a C viewer plugin. So the controls live in a small Tk window
that sits next to the MuJoCo one.

Both windows are driven from the SAME thread on purpose. Tk is created here and
pumped with ``root.update()`` from the replay loop instead of running
``mainloop()`` in a worker thread: GLFW and Tcl then never touch each other's
state, and the frame delay the loop already pays doubles as the UI refresh.

Everything degrades quietly. If Tk is missing or there is no display, ``Controls``
reports ``ok == False`` and replay falls back to ``--speed``.
"""

from __future__ import annotations

import contextlib
import time
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import tkinter as tk
    from collections.abc import Callable
    from tkinter import Button
    from types import ModuleType

FRAME_DT = 0.025  # ~40 fps, the preview's wall-clock frame budget
MIN_SPEED = 0.25
MAX_SPEED = 8.0

BACKDROP = "#141a22"
PANEL = "#1c2430"
TEXT = "#dfe7ef"
MUTED = "#8fa3b8"
ACCENT = "#72dfbe"


class Abort(Exception):
    """Raised out of a running playback loop when the user quits."""


class Restart(Exception):
    """Raised when the user asks to play the run again from the first view.

    Distinct from ``Abort`` because the replay loop must not exit: it drops the
    pass it is in the middle of and starts over immediately. Latching the
    request instead would make the button look broken for as long as the pass
    still has to run - up to ten seconds on the demo dataset.
    """


class Playback:
    """The mutable state the control window writes and the loop reads.

    Kept free of Tk so the loop logic can be exercised without a display.
    """

    def __init__(self, speed: float = 4.0, *, on_poll: Callable[[], None] | None = None) -> None:
        self.speed = self._clamp(speed)
        self.paused = False
        self.reset = False
        self.quit = False
        self.finished = False
        self.view = ""
        self.index = 0
        self.total = 0
        self.ui: Controls | None = None  # set to a Controls instance once one exists
        # Set by the replay loop to "is the 3D window still open?". Without it a
        # pause would outlive the viewer it belongs to and block forever.
        self.stop_check: Callable[[], bool] | None = None
        self.on_poll = on_poll

    @staticmethod
    def _clamp(value: float) -> float:
        return min(MAX_SPEED, max(MIN_SPEED, float(value)))

    # -- read by the loop -------------------------------------------------
    def get_speed(self) -> float:
        return self._clamp(self.speed)

    def pump(self) -> None:
        """Refresh the control window without blocking the loop."""
        if self.ui is not None:
            self.ui.poll()
        if self.on_poll is not None:
            self.on_poll()

    def step(self) -> None:
        """Frame hook: honour quit, restart and pause, in that order.

        Called once per drawn frame from the execution loop, which is why it
        takes no arguments - and why every playback mode funnels through it
        instead of each keeping its own copy of the pause logic.
        """
        self.pump()
        if self.quit or (self.stop_check is not None and not self.stop_check()):
            raise Abort()
        if self.reset:
            raise Restart()
        if self.paused:
            self.wait_while_paused()
            if self.quit:
                raise Abort()
            if self.reset:
                raise Restart()

    def wait_while_paused(self) -> None:
        """Block the loop while paused, still responding to reset/quit/close.

        The viewer can go away while we are parked here - the user closes the 3D
        window but leaves the panel open - so the loop asks ``stop_check`` too and
        treats "the window I am driving is gone" as a quit.
        """
        while self.paused and not self.quit and not self.reset:
            if self.stop_check is not None and not self.stop_check():
                self.quit = True
                self.paused = False
                return
            self.pump()
            time.sleep(0.02)

    def take_reset(self) -> bool:
        if not self.reset:
            return False
        self.reset = False
        self.paused = False
        return True

    # -- written by the loop ----------------------------------------------
    def start(self, total: int) -> None:
        self.finished = False
        self.total = total
        self.index = 0
        self.view = ""

    def at_view(self, index: int, view_id: str) -> None:
        self.index = index
        self.view = view_id

    def finish(self) -> None:
        self.finished = True


class Controls:
    """A Tk window with a speed slider, a replay button and a pause toggle.

    ``ok`` is False when Tk or the display is unavailable; ``error`` then says
    why, so the caller can print it instead of failing silently.
    """

    def __init__(self, state: Playback, title: str | None = None) -> None:
        self.state = state
        self.root = None
        self.error = None
        self._labels: dict[str, tk.Label] = {}
        try:
            import tkinter as tk
        except Exception as error:  # pragma: no cover
            self.error = str(error)
            return
        try:
            root = tk.Tk()
        except Exception as error:  # pragma: no cover
            self.error = str(error)
            return
        try:
            self._build(tk, root, title or "Replay controls")
        except Exception as error:  # pragma: no cover
            self.error = str(error)
            with contextlib.suppress(Exception):
                root.destroy()
            self.root = None
            return
        self.root = root
        state.ui = self

    # -- construction ------------------------------------------------------
    def _build(self, tk: ModuleType, root: tk.Tk, title: str) -> None:
        root.title(title)
        root.configure(bg=BACKDROP)
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self._quit)

        wrap = tk.Frame(root, bg=BACKDROP, padx=16, pady=14)
        wrap.pack(fill="both", expand=True)

        tk.Label(wrap, text="Replay controls", bg=BACKDROP, fg=ACCENT, font=("TkDefaultFont", 11, "bold")).pack(
            anchor="w"
        )

        self._labels["view"] = tk.Label(wrap, text="Ready", bg=BACKDROP, fg=TEXT, font=("TkDefaultFont", 10))
        self._labels["view"].pack(anchor="w", pady=(10, 2))

        row = tk.Frame(wrap, bg=BACKDROP)
        row.pack(fill="x", pady=(10, 0))
        tk.Label(row, text="Speed", bg=BACKDROP, fg=MUTED).pack(side="left")
        self._labels["speed"] = tk.Label(row, text="", bg=BACKDROP, fg=ACCENT, font=("TkDefaultFont", 10, "bold"))
        self._labels["speed"].pack(side="right")

        self.scale = tk.Scale(
            wrap,
            from_=MIN_SPEED,
            to=MAX_SPEED,
            resolution=0.25,
            orient="horizontal",
            length=300,
            showvalue=False,
            bg=PANEL,
            fg=TEXT,
            troughcolor=BACKDROP,
            highlightthickness=0,
            activebackground=ACCENT,
            command=self._on_speed,
        )
        self.scale.set(self.state.get_speed())
        self.scale.pack(fill="x", pady=(4, 0))

        hint = tk.Frame(wrap, bg=BACKDROP)
        hint.pack(fill="x")
        tk.Label(hint, text=f"{MIN_SPEED:g}×", bg=BACKDROP, fg=MUTED, font=("TkDefaultFont", 8)).pack(side="left")
        tk.Label(hint, text="1x realtime", bg=BACKDROP, fg=MUTED, font=("TkDefaultFont", 8)).pack(
            side="left", padx=(26, 0)
        )
        tk.Label(hint, text=f"{MAX_SPEED:g}×", bg=BACKDROP, fg=MUTED, font=("TkDefaultFont", 8)).pack(side="right")

        buttons = tk.Frame(wrap, bg=BACKDROP)
        buttons.pack(fill="x", pady=(14, 0))
        self._button(tk, buttons, "Replay (R)", self._reset).pack(side="left")
        self._pause_button = self._button(tk, buttons, "Pause (Space)", self._toggle)
        self._pause_button.pack(side="left", padx=6)
        self._button(tk, buttons, "Quit (Esc)", self._quit).pack(side="left")

        tk.Label(
            wrap,
            text="Playback speed only. Recorded data stays the same.",
            bg=BACKDROP,
            fg=MUTED,
            font=("TkDefaultFont", 8),
        ).pack(anchor="w", pady=(12, 0))

        root.bind("<space>", lambda _event: self._toggle())
        root.bind("<r>", lambda _event: self._reset())
        root.bind("<R>", lambda _event: self._reset())
        root.bind("<Escape>", lambda _event: self._quit())

        self._refresh()

    def _button(self, tk: ModuleType, parent: tk.Misc, text: str, command: Callable[[], None]) -> tk.Button:
        widget: Button = tk.Button(
            parent,
            text=text,
            command=command,
            bg=PANEL,
            fg=TEXT,
            relief="flat",
            bd=0,
            padx=12,
            pady=6,
            activebackground=ACCENT,
            activeforeground=BACKDROP,
            highlightthickness=0,
            font=("TkDefaultFont", 9),
        )

        return widget

    def _on_speed(self, value: str) -> None:
        with contextlib.suppress(TypeError, ValueError):
            self.state.speed = float(value)
        self._refresh()

    def _reset(self) -> None:
        self.state.reset = True
        self.state.paused = False
        self._refresh()

    def _toggle(self) -> None:
        self.state.paused = not self.state.paused
        self._refresh()

    def _quit(self) -> None:
        self.state.quit = True

    # -- pumping -----------------------------------------------------------
    @property
    def ok(self) -> bool:
        return self.root is not None

    def poll(self) -> None:
        """Process pending Tk events. Never blocks, never raises."""
        if self.root is None:
            return
        try:
            self._refresh()
            self.root.update()
        except Exception:
            # The window went away underneath us; keep the replay running but
            # stop pretending we can still drive it.
            self.root = None
            if self.state.ui is self:
                self.state.ui = None

    def step(self) -> None:
        """Compatibility shim: prefer ``Playback.step``, which is a no-op here."""
        self.poll()

    def _refresh(self) -> None:
        if self.root is None:
            return
        speed = self.state.get_speed()
        self._labels["speed"].configure(text=f"{speed:.2f}x")
        if self.state.finished:
            view = f"Finished - {self.state.total} views"
        elif self.state.view:
            view = f"{self.state.view}   {self.state.index} / {self.state.total}"
        else:
            view = "Ready"
        self._labels["view"].configure(text=view)
        self._pause_button.configure(text="Resume (Space)" if self.state.paused else "Pause (Space)")

    def close(self) -> None:
        if self.root is None:
            if self.state.ui is self:
                self.state.ui = None
            return
        with contextlib.suppress(Exception):
            self.root.destroy()
        self.root = None
        if self.state.ui is self:
            self.state.ui = None
