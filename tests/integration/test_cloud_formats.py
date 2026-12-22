"""PCD field ordering, LZF references and import error diagnostics."""

import struct

import numpy as np
import pytest

from viewpoint.perception.cloud_io import read_cloud

PCD = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 2\nHEIGHT 2\nDATA "
PLY = b"ply\nformat ascii 1.0\n"


def test_compressed_cloud_overlapping_references(tmp_path):
    path = tmp_path / "grid.pcd"
    # Store four X coordinates literally, repeat the first two for Y,
    # then repeat the last pair for the remaining Y and Z coordinates.
    data = b"\x0f" + struct.pack("<4f", 1, 2, 3, 4) + b"\xc0\x0f\xe0\x0f\x07"
    path.write_bytes(PCD + b"binary_compressed\n" + struct.pack("<II", len(data), 48) + data)
    xyz, colors = read_cloud(path, "mm")
    np.testing.assert_array_equal(xyz, [[1, 1, 1], [2, 2, 2], [3, 1, 1], [4, 2, 2]])
    assert colors.shape == (4, 3)


@pytest.mark.parametrize(
    ("content", "error"),
    [
        (b"wrong\n", "Expected a PLY"),
        (b"ply\n", "Incomplete"),
        (b"ply\nformat ascii 2.0\n", "version"),
        (b"ply\nformat unknown 1.0\nend_header\n", "encoding"),
        (PLY + b"element vertex -1\nend_header\n", "count"),
        (PLY + b"element vertex 0\nend_header\n", "no vertices"),
        (PLY + b"element face 2\nend_header\n0\n", "Truncated"),
        (PLY + b"element vertex 1\nproperty list uchar int indices\nend_header\n", "scalar"),
        (b"ply\nformat binary_big_endian 1.0\nelement vertex 4\nproperty float x\nend_header\n", "Truncated"),
        (PCD + b"binary\n", "Truncated"),
        (PCD + b"other\n", "encoding"),
        (PCD.replace(b"WIDTH 2", b"WIDTH 0") + b"ascii\n", "point count"),
        (PCD.replace(b"F F F", b"F F") + b"ascii\n", "layout"),
        (PCD + b"binary_compressed\n" + struct.pack("<II", 2, 48) + b"\x20\x00", "reference"),
        (PCD + b"binary_compressed\n" + struct.pack("<II", 2, 48) + b"\x03\x00", "literal"),
        (PCD + b"binary_compressed\n" + struct.pack("<II", 2, 48) + b"\x00\x00", "decompressed size"),
        (PCD + b"binary_compressed\n" + struct.pack("<II", 2, 52), "compressed PCD sizes"),
    ],
)
def test_import_diagnostics(tmp_path, content, error):
    path = tmp_path / ("scan.pcd" if content.startswith(b"FIELDS") else "scan.ply")
    path.write_bytes(content)
    with pytest.raises(ValueError, match=error):
        read_cloud(path, "mm")
