"""Replay and export saved MuJoCo joint paths."""

from __future__ import annotations

import json
import sys
import time
from itertools import pairwise
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from PIL import Image, ImageDraw

from viewpoint.simulation.config import load_config
from viewpoint.simulation.playback import FRAME_DT, Abort, Controls, Playback, Restart

if TYPE_CHECKING:
    from collections.abc import Callable

    from viewpoint.core.types import Record

    from .viewer import Viewer
    from .world import World


def _running(world: World) -> bool:
    return True if world.viewer is None else world.viewer.is_running()


def _kinematic_view(
    world: World,
    motion: Record,
    path: list[list[float]],
    state: Playback,
    edge_duration: Callable[[float, Record], float],
) -> None:
    """Walk one joint path in virtual time, so the slider acts immediately.

    Progress along an edge is advanced by ``FRAME_DT * speed / duration`` per
    drawn frame instead of by a fixed sample stride: changing the slider then
    changes how fast the arm covers the remaining distance, rather than
    re-timing a ladder that was fixed when the view started.

    Pause, restart and quit all arrive through ``state.step()`` so this mode
    cannot drift from the physics one.
    """
    for left, right in pairwise(path):
        a, b = np.array(left), np.array(right)
        duration = max(edge_duration(float(np.max(np.abs(b - a))), motion), 1e-9)
        u = 0.0
        while u < 1.0:
            state.step()
            world.set_q(a + (b - a) * u)
            if world.viewer is not None:
                world.viewer.sync()
                time.sleep(FRAME_DT)
            u += FRAME_DT * state.get_speed() / duration
    world.set_q(np.array(path[-1]))


def replay(
    result: str | Path,
    gui: bool = True,
    gif: str | Path | None = None,
    physics: bool = False,
    speed: float = 1.0,
    controls: bool = True,
    *,
    poll: Callable[[], None] | None = None,
    on_view: Callable[[Record], None] | None = None,
    hold_open: bool = True,
    viewer_factory: Callable[..., Viewer] | None = None,
) -> None:
    from viewpoint.simulation.execution import edge_duration
    from viewpoint.simulation.motion import interpolate, path_free
    from viewpoint.simulation.world import World

    root = Path(result)
    cfg = load_config(root / "config.json")
    motion = cfg["motion"]
    views = json.loads((root / "views.json").read_text(encoding="utf-8"))
    if not views:
        raise ValueError("No accepted views to replay")
    if gif and physics:
        # The gif frames come from the kinematic preview, which walks the path
        # without stepping physics. Refusing is better than the silent no-op
        # this used to be: --physics won the branch and no file was written.
        raise ValueError("--gif renders the kinematic preview and cannot be combined with --physics")
    if gif:
        # A gif is a batch job: rendering is offscreen, so a window would only
        # sit there asking to be closed while the file is already being written.
        gui = False
    state = Playback(speed, on_poll=poll)
    panel = Controls(state) if (gui and controls and not gif) else None
    if panel is not None and not panel.ok:
        print(f"Replay controls unavailable ({panel.error}). Continuing at --speed.", file=sys.stderr)
        panel = None
    frames = []
    with World(cfg, gui=gui, speed=state.get_speed(), viewer_factory=viewer_factory) as world:
        world.speed_source = state.get_speed
        state.stop_check = lambda: _running(world)
        world.frame_hook = state.step if panel is not None or poll is not None else None
        try:
            while True:
                state.start(len(views))
                aborted = restarted = False
                for index, view in enumerate(views):
                    state.pump()
                    if not _running(world) or state.quit:
                        aborted = True
                        break
                    path = view["path_q_rad"]
                    if not path_free(world, path):
                        raise RuntimeError("Replay path failed collision revalidation")
                    world.set_q(path[0])
                    state.at_view(index + 1, view["id"])
                    try:
                        if physics:
                            world.execute(path)
                        elif gif:
                            for a, b in pairwise(path):
                                for q in interpolate(np.array(a), np.array(b), 0.16):
                                    world.set_q(q)
                                    scene = Image.fromarray(world.overview()).resize((660, 440))
                                    rgb = Image.fromarray(world.render(world.camera_pose())[0]).resize((320, 180))
                                    canvas = Image.new("RGB", (1000, 440), "#0e1825")
                                    canvas.paste(scene, (0, 0))
                                    canvas.paste(rgb, (670, 125))
                                    d = ImageDraw.Draw(canvas)
                                    d.text((680, 24), "MUJOCO / myCobot Pro 630", fill="#72dfbe")
                                    d.text(
                                        (680, 60), f"Height: {view['height_above_tray_m'] * 1000:.0f} mm", fill="white"
                                    )
                                    d.text((680, 86), view["id"], fill="white")
                                    d.text((680, 340), "KINEMATIC PATH PREVIEW", fill="#a0b3c5")
                                    frames.append(canvas)
                            world.set_q(np.array(path[-1]))
                        else:
                            _kinematic_view(world, motion, path, state, edge_duration)
                    except Restart:
                        restarted = True
                        break
                    except Abort:
                        aborted = True
                        break
                    if panel is not None:
                        panel.poll()
                    if on_view is not None:
                        on_view(view)
                    if gif:
                        # Rendering a gif takes ~20 s; without this the command
                        # looks hung for the whole run.
                        print(f"  [{index + 1}/{len(views)}] {view['id']}: {len(frames)} frames", flush=True)
                        frames.extend([frames[-1].copy()] * 2)
                if gif:
                    if not frames:
                        raise RuntimeError("No frames were rendered for the gif")
                    written = Path(gif)
                    written.parent.mkdir(parents=True, exist_ok=True)
                    frames[0].save(
                        written, save_all=True, append_images=frames[1:], duration=120, loop=0, optimize=True
                    )
                    print(f"Wrote {written} ({len(frames)} frames, {written.stat().st_size / 1e6:.1f} MB)", flush=True)
                    break
                if restarted:
                    # Drop this pass and start over now, without waiting for it
                    # to finish: the button has to feel immediate.
                    state.take_reset()
                    continue
                if aborted or world.viewer is None or not hold_open:
                    break
                # Keep the window alive so Replay still works.
                state.finish()
                again = False
                while _running(world):
                    if panel is not None:
                        panel.poll()
                    # Sync unconditionally: if the panel died (root gone) the
                    # window must keep repainting instead of looking hung.
                    world.viewer.sync()
                    if state.take_reset():
                        again = True
                        break
                    if state.quit:
                        break
                    time.sleep(0.03)
                if not again:
                    break
        finally:
            if panel is not None:
                panel.close()
