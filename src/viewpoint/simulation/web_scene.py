"""Browser-only workcell presentation helpers."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from mujoco import MjvCamera, MjvOption, Renderer

    from viewpoint.simulation.world import World


def set_camera_preset(camera: MjvCamera, action: str) -> None:
    camera.lookat[:] = [0.12, 0, 0.31] if action == "home" else [0.28, 0, 0.28]
    camera.distance = 2.35 if action == "home" else 1.35
    camera.azimuth, camera.elevation = {"home": (45, -20), "top": (90, -89), "front": (90, 0)}[action]


def update_scene(renderer: Renderer, world: World, camera: MjvCamera, option: MjvOption) -> None:
    import mujoco

    renderer.update_scene(world.data, camera=camera, scene_option=option)
    hidden = {world.model.geom("col_camera_housing").id}
    for index in range(renderer.scene.ngeom):
        geom = renderer.scene.geoms[index]
        if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and geom.objid in hidden:
            geom.rgba[3] = 0
