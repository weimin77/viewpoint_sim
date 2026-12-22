import struct
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np

from viewpoint.perception.cloud_io import read_cloud, write_ply
from viewpoint.robot.workcell import import_scene

XYZ = np.array([[1, 2, 3], [4, 5, 6], [2, 4, 9], [6, 7, 8]], dtype=float)
COLORS = np.array([[100, 150, 255], [250, 50, 120], [8, 0, 30], [0, 17, 88]], dtype=np.uint8)


class CloudFileTests(TestCase):
    def test_ascii_ply_in_meters_round_trips_as_binary_mm(self):
        header = (
            "ply\nformat ascii 1.0\nelement vertex 4\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\n"
            "element face 1\nproperty list uchar int vertex_indices\nend_header\n"
        )
        rows = "\n".join(" ".join(map(str, row)) for row in np.column_stack((XYZ, COLORS)).astype(int))
        with TemporaryDirectory() as temp:
            source = Path(temp) / "original.ply"
            source.write_text(header + rows + "\n3 0 1 2\n", encoding="ascii")
            xyz, colors = read_cloud(source, "m")
            np.testing.assert_allclose(xyz, XYZ * 1000)
            np.testing.assert_array_equal(colors, COLORS)
            output = Path(temp) / "scene.ply"
            write_ply(output, xyz, colors)
            exported_xyz, exported_colors = read_cloud(output, "mm")
            np.testing.assert_array_equal(exported_xyz, xyz)
            np.testing.assert_array_equal(exported_colors, colors)

    def test_pcd_encodings_preserve_xyz_and_packed_colors(self):
        color = COLORS.astype(np.uint32) @ np.array([65536, 256, 1], dtype=np.uint32)
        point = np.empty(4, dtype=[(key, "<f4") for key in "xyz"] + [("rgb", "<u4")])
        for index, key in enumerate("xyz"):
            point[key] = XYZ[:, index]
        point["rgb"] = color
        field_data = b"".join(point[key].tobytes() for key in ("x", "y", "z", "rgb"))
        # LZF literal runs plus field-major PCD storage.
        compressed = b"".join(bytes([len(part) - 1]) + part for part in (field_data[:32], field_data[32:]))
        bodies = {
            "ascii": "\n".join(" ".join(map(str, [*xyz, rgb])) for xyz, rgb in zip(XYZ, color, strict=False)).encode(),
            "binary": point.tobytes(),
            "binary_compressed": struct.pack("<II", len(compressed), len(field_data)) + compressed,
        }
        with TemporaryDirectory() as temp:
            for layout, body in bodies.items():
                with self.subTest(layout=layout):
                    path = Path(temp) / f"{layout}.pcd"
                    header = (
                        f"VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\n"
                        f"COUNT 1 1 1 1\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA {layout}\n"
                    )
                    path.write_bytes(header.encode() + body)
                    xyz, colors = read_cloud(path, "mm")
                    np.testing.assert_allclose(xyz, XYZ)
                    np.testing.assert_array_equal(colors, COLORS)

    def test_scene_registers_imported_points_to_b_after_unit_conversion(self):
        with TemporaryDirectory() as temp:
            path = Path(temp) / "camera.ply"
            write_ply(path, XYZ / 1000, COLORS)
            transform = np.array([[0, -1, 0, 25], [1, 0, 0, 50], [0, 0, 1, 75], [0, 0, 0, 1]])
            scene = import_scene(path, "m", transform)
            x, y, z = XYZ.T
            np.testing.assert_allclose(scene.xyz_mm, np.column_stack((25 - y, 50 + x, 75 + z)))
            np.testing.assert_array_equal(scene.colors, COLORS)
            self.assertIsNone(scene.camera)
