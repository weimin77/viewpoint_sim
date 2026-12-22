"""MuJoCo 3.3 bindings used by Viewpoint."""

from collections.abc import Sequence
from typing import Any

import numpy as np
from numpy.typing import NDArray

_F = NDArray[np.float64]
_I = NDArray[np.int32]

class _Entity:
    name: str
    id: int

class _Options:
    timestep: float

class MjModel:
    nbody: int
    ngeom: int
    opt: _Options
    jnt_qposadr: _I
    jnt_dofadr: _I
    body_mocapid: _I
    geom_bodyid: _I
    geom_group: _I
    geom_rbound: _F
    cam_sensorsize: _F
    cam_intrinsic: _F
    cam_resolution: _I
    @staticmethod
    def from_xml_string(xml: str) -> MjModel: ...
    def body(self, key: int | str) -> _Entity: ...
    def geom(self, key: int | str) -> _Entity: ...
    def camera(self, key: int | str) -> _Entity: ...
    def site(self, key: int | str) -> _Entity: ...
    def joint(self, key: int | str) -> _Entity: ...

class MjData:
    def __init__(self, model: MjModel) -> None: ...
    geom_xpos: _F
    qpos: _F
    qvel: _F
    ctrl: _F
    qacc_warmstart: _F
    xmat: _F
    xpos: _F
    site_xmat: _F
    site_xpos: _F
    mocap_pos: _F
    mocap_quat: _F

class MjvCamera:
    lookat: _F
    distance: float
    azimuth: float
    elevation: float

class MjvOption:
    geomgroup: NDArray[np.uint8]

class _Geom:
    objid: int
    objtype: int
    rgba: NDArray[np.float32]

class _Scene:
    ngeom: int
    geoms: Sequence[_Geom]

class Renderer:
    def __enter__(self) -> Renderer: ...
    def __exit__(self, *args: object) -> None: ...
    scene: _Scene
    def __init__(self, model: MjModel, height: int = ..., width: int = ...) -> None: ...
    def update_scene(self, data: MjData, camera: MjvCamera | str, scene_option: MjvOption) -> None: ...
    def render(self) -> NDArray[Any]: ...
    def close(self) -> None: ...
    def enable_depth_rendering(self) -> None: ...
    def disable_depth_rendering(self) -> None: ...
    def enable_segmentation_rendering(self) -> None: ...
    def disable_segmentation_rendering(self) -> None: ...

class mjtMouse(int):
    mjMOUSE_MOVE_V: mjtMouse
    mjMOUSE_ROTATE_V: mjtMouse
    mjMOUSE_ZOOM: mjtMouse

class mjtObj(int):
    mjOBJ_BODY: mjtObj
    mjOBJ_GEOM: mjtObj

def mj_forward(model: MjModel, data: MjData) -> None: ...
def mj_step(model: MjModel, data: MjData) -> None: ...
def mj_camlight(model: MjModel, data: MjData) -> None: ...
def mj_kinematics(model: MjModel, data: MjData) -> None: ...
def mj_id2name(model: MjModel, kind: mjtObj, index: int) -> str: ...
def mjv_defaultOption(option: MjvOption) -> None: ...
def mj_geomDistance(
    model: MjModel, data: MjData, first: int, second: int, limit: float, segment: _F | None
) -> float: ...
def mjv_moveCamera(
    model: MjModel, action: mjtMouse, dx: float, dy: float, scene: _Scene, camera: MjvCamera
) -> None: ...
