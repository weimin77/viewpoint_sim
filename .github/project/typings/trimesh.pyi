from pathlib import Path

import numpy as np
from numpy.typing import NDArray

class Trimesh:
    extents: NDArray[np.float64]
    faces: NDArray[np.int64]
    def apply_scale(self, scale: float) -> None: ...
    def export(self, path: Path) -> None: ...

class Scene:
    def to_geometry(self) -> Trimesh: ...

def load(path: Path, *, force: str) -> Scene: ...
