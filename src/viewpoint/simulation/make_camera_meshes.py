"""Generate the rounded-rectangle camera plates as OBJ meshes.

The numbers here must match ``configs/default.json`` (adapter_size_m,
official_adapter_size_m, body_size_m and the corner radii). Run this after
changing them:

    python -m viewpoint.simulation.make_camera_meshes

Each prism is centred on the origin with its thickness along +X (the link6 tool
axis), so it can be placed with a plain ``pos`` in the model.
"""

from __future__ import annotations

import math
from pathlib import Path

ROOT = Path.cwd()
OUT = ROOT / "assets" / "mycobot_pro_630"
ARC_STEPS = 8


def rounded_outline(width: float, height: float, radius: float) -> list[tuple[float, float]]:
    """Counter-clockwise (y, z) outline of a rounded rectangle."""
    radius = min(radius, width / 2.0, height / 2.0)
    half_w, half_h = width / 2.0 - radius, height / 2.0 - radius
    points = []
    corners = ((half_w, -half_h, -90.0), (half_w, half_h, 0.0), (-half_w, half_h, 90.0), (-half_w, -half_h, 180.0))
    for cy, cz, start in corners:
        for step in range(ARC_STEPS + 1):
            angle = math.radians(start + 90.0 * step / ARC_STEPS)
            points.append((cy + radius * math.cos(angle), cz + radius * math.sin(angle)))
    return points


def write_prism(path: Path, width: float, height: float, thickness: float, radius: float, name: str) -> None:
    """Write a rounded prism; inputs are millimetres, vertices are metres."""
    outline = rounded_outline(width, height, radius)
    count = len(outline)
    x0, x1 = -thickness / 2000.0, thickness / 2000.0
    lines = [f"# {name}: rounded rectangle {width:g} x {height:g} x {thickness:g} mm, r={radius:g}"]
    # vertices: front face (x1), back face (x0), two face centres
    for x in (x1, x0):
        for y, z in outline:
            lines.append(f"v {x:.6f} {y / 1000.0:.6f} {z / 1000.0:.6f}")
    lines.append(f"v {x1:.6f} 0.000000 0.000000")
    lines.append(f"v {x0:.6f} 0.000000 0.000000")
    front_center, back_center = 2 * count, 2 * count + 1
    faces: list[tuple[int, ...]] = []
    for index in range(count):
        nxt = (index + 1) % count
        # front face (normal +x) and back face (normal -x)
        faces.append((front_center + 1, index + 1, nxt + 1))
        faces.append((back_center + 1, count + nxt + 1, count + index + 1))
        # side quad
        faces.append((index + 1, count + index + 1, count + nxt + 1, nxt + 1))
    for face in faces:
        lines.append("f " + " ".join(str(index) for index in face))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {path} ({len(outline)} outline points)")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    write_prism(OUT / "camera_plate.obj", 72.0, 66.0, 3.0, 14.0, "printed adapter plate")
    write_prism(OUT / "official_adapter.obj", 74.0, 70.0, 9.0, 12.0, "official wrist adapter")
    write_prism(OUT / "camera_body.obj", 42.0, 42.0, 23.0, 3.0, "D405 body")


if __name__ == "__main__":
    main()
