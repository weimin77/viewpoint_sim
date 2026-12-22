"""Read XYZ and optional RGB from PCD and PLY point-cloud files."""

from __future__ import annotations

import struct
from functools import partial
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Callable
    from typing import Any, BinaryIO

    from numpy.typing import NDArray

    from viewpoint.core.types import FloatArray, ImageArray

PLY_TYPES = {
    "char": "i1",
    "int8": "i1",
    "uchar": "u1",
    "uint8": "u1",
    "short": "i2",
    "int16": "i2",
    "ushort": "u2",
    "uint16": "u2",
    "int": "i4",
    "int32": "i4",
    "uint": "u4",
    "uint32": "u4",
    "float": "f4",
    "float32": "f4",
    "double": "f8",
    "float64": "f8",
}
RGB_FRAME = "RGB optical frame, millimeters"


def _tokens(stream: BinaryIO) -> list[str]:
    line = stream.readline(65537)
    if not line or len(line) > 65536:
        raise ValueError("Incomplete or malformed point-cloud header")
    return line.decode("ascii").split()


def _read_ascii(stream: BinaryIO, names: list[str], counts: list[int], count: int) -> dict[str, NDArray[Any]]:
    columns = np.loadtxt(stream, dtype=float, max_rows=count, ndmin=2)
    if columns.shape != (count, sum(counts)):
        raise ValueError("ASCII data does not match the declared point layout")
    starts = np.cumsum([0, *counts[:-1]])
    return {
        name: columns[:, offset : offset + size].squeeze(axis=1) if size == 1 else columns[:, offset : offset + size]
        for name, offset, size in zip(names, starts, counts, strict=False)
    }


def _ply(stream: BinaryIO, size: int, *, allow_camera_frame: bool) -> dict[str, NDArray[Any]]:
    if _tokens(stream) != ["ply"]:
        raise ValueError("Expected a PLY header")
    elements: list[tuple[str, int, list[list[str]]]] = []
    layout = None
    while True:
        row = _tokens(stream)
        if not row:
            continue
        key, *values = row
        if key == "end_header":
            break
        if not allow_camera_frame and key == "comment" and " ".join(values) == RGB_FRAME:
            raise ValueError("Load T_B_cloud before importing this RGB optical-frame cloud")
        if key == "format":
            layout, version = values
            if version != "1.0":
                raise ValueError("Expected PLY version 1.0")
        if key == "element":
            name, count_text = values
            elements.append((name, int(count_text), []))
        elif key == "property":
            elements[-1][2].append(values)
    if layout not in ("ascii", "binary_little_endian", "binary_big_endian"):
        raise ValueError("Unsupported PLY encoding")
    endian = ">" if layout == "binary_big_endian" else "<"
    for name, count, properties in elements:
        if count < 0 or count > size:
            raise ValueError("Invalid PLY element count")
        if not count:
            continue
        if name != "vertex" and layout == "ascii":
            for _ in range(count):
                if not stream.readline():
                    raise ValueError("Truncated PLY element data")
            continue
        if any(prop[0] == "list" for prop in properties):
            raise ValueError("PLY needs scalar vertex fields and vertices before binary face lists")
        fields = [field for _, field in properties]
        dtype = np.dtype([(field, endian + PLY_TYPES[kind]) for kind, field in properties])
        if layout == "ascii":
            ascii_fields = _read_ascii(stream, fields, [1] * len(fields), count)
            return {field: ascii_fields[field].astype(dtype[field]) for field in fields}
        if stream.tell() + dtype.itemsize * count > size:
            raise ValueError("Truncated PLY binary data")
        if name == "vertex":
            data = np.fromfile(stream, dtype=dtype, count=count)
            return {field: data[field] for field in fields}
        stream.seek(dtype.itemsize * count, 1)
    raise ValueError("PLY has no vertices")


def _lzf(data: bytes, expected: int) -> bytearray:
    output = bytearray()
    index = 0
    while index < len(data):
        control = data[index]
        index += 1
        if control < 32:
            length = control + 1
            if index + length > len(data) or len(output) + length > expected:
                raise ValueError("Invalid PCD compressed literal")
            output.extend(data[index : index + length])
            index += length
            continue
        length = control >> 5
        if length == 7:
            length += data[index]
            index += 1
        source = len(output) - ((control & 31) << 8) - data[index] - 1
        index += 1
        length += 2
        if source < 0 or len(output) + length > expected:
            raise ValueError("Invalid PCD compressed reference")
        span = len(output) - source
        if span >= length:
            output.extend(output[source : source + length])
        else:
            for offset in range(length):
                output.append(output[source + offset])
    if len(output) != expected:
        raise ValueError("PCD decompressed size does not match its header")
    return output


def _pcd(stream: BinaryIO, size: int) -> dict[str, NDArray[Any]]:
    header = {}
    while "DATA" not in header:
        row = _tokens(stream)
        if row and not row[0].startswith("#"):
            header[row[0].upper()] = row[1:]
    names = [name if name != "_" else f"_padding_{i}" for i, name in enumerate(header["FIELDS"])]
    sizes = list(map(int, header["SIZE"]))
    kinds = header["TYPE"]
    counts = list(map(int, header.get("COUNT", ["1"] * len(names))))
    if not len(names) == len(sizes) == len(kinds) == len(counts) or min(counts) < 1:
        raise ValueError("Inconsistent PCD field layout")
    if "POINTS" in header:
        count = int(header["POINTS"][0])
    else:
        count = int(header["WIDTH"][0]) * int(header.get("HEIGHT", ["1"])[0])
    if count <= 0 or count > size * 264:
        raise ValueError("Invalid PCD point count")
    scalar = [
        np.dtype("<" + {"I": "i", "U": "u", "F": "f"}[kind] + str(width))
        for kind, width in zip(kinds, sizes, strict=False)
    ]
    layout = header["DATA"][0].lower()
    if layout == "ascii":
        fields = _read_ascii(stream, names, counts, count)
        for name in ("rgb", "rgba"):
            if name in fields:
                fields[name] = fields[name].astype(scalar[names.index(name)])
        return fields
    dtype = np.dtype(
        [
            (name, scalar_type, (width,)) if width != 1 else (name, scalar_type)
            for name, scalar_type, width in zip(names, scalar, counts, strict=False)
        ]
    )
    expected = dtype.itemsize * count
    if layout == "binary":
        if stream.tell() + expected > size:
            raise ValueError("Truncated PCD binary data")
        data = np.fromfile(stream, dtype=dtype, count=count)
        return {name: data[name] for name in names}
    if layout != "binary_compressed":
        raise ValueError("Unsupported PCD encoding")
    compressed, uncompressed = struct.unpack("<II", stream.read(8))
    if uncompressed != expected or compressed > size - stream.tell() or expected > compressed * 264:
        raise ValueError("Invalid compressed PCD sizes")
    decoded = _lzf(stream.read(compressed), expected)
    result = {}
    offset = 0
    for name, scalar_type, width in zip(names, scalar, counts, strict=False):
        field = np.frombuffer(decoded, dtype=scalar_type, count=count * width, offset=offset)
        result[name] = field if width == 1 else field.reshape(count, width)
        offset += field.nbytes
    return result


def read_cloud(path: str | Path, units: str, *, allow_camera_frame: bool = True) -> tuple[FloatArray, ImageArray]:
    path = Path(path)
    readers: dict[str, Callable[[BinaryIO, int], dict[str, NDArray[Any]]]] = {
        ".ply": partial(_ply, allow_camera_frame=allow_camera_frame),
        ".pcd": _pcd,
    }
    reader = readers.get(path.suffix.lower())
    if reader is None:
        raise ValueError("Select a .pcd or .ply point-cloud file")
    if units not in ("mm", "m"):
        raise ValueError("Select whether the point cloud uses mm or m")
    try:
        with path.open("rb") as stream:
            fields = reader(stream, path.stat().st_size)
        xyz = np.column_stack([fields[axis] for axis in "xyz"]).astype(float)
        if xyz.shape[1] != 3:
            raise ValueError("XYZ fields must be scalar")
        components = next(
            (keys for keys in (("red", "green", "blue"), ("r", "g", "b")) if all(key in fields for key in keys)), ()
        )
        if components:
            colors = np.column_stack([fields[key] for key in components])
        elif "rgb" in fields or "rgba" in fields:
            packed = fields["rgb"] if "rgb" in fields else fields["rgba"]
            rgb = packed.astype("<f4").view("<u4") if packed.dtype.kind == "f" else packed.astype("<u4")
            colors = np.column_stack([(rgb >> shift) & 255 for shift in (16, 8, 0)])
        else:
            colors = np.broadcast_to([139, 163, 190], xyz.shape)
        if colors.shape != xyz.shape:
            raise ValueError("RGB fields must be scalar")
    except (KeyError, IndexError, TypeError, ValueError, struct.error) as error:
        raise ValueError(f"Could not read {path.name}: {error}") from error
    valid = np.isfinite(xyz).all(axis=1)
    if valid.sum() < 4:
        raise ValueError("Point cloud contains fewer than four valid XYZ points")
    if units == "m":
        xyz *= 1000
    colors = np.nan_to_num(colors[valid])
    if components and colors.dtype.kind == "f" and colors.min() >= 0 and colors.max() <= 1:
        colors = colors * 255
    return xyz[valid], np.clip(colors, 0, 255).astype(np.uint8)


def write_ply(path: str | Path, xyz_mm: FloatArray, colors: ImageArray, *, camera_frame: bool = False) -> None:
    """Export XYZ in millimeters, with one RGB color per vertex."""
    fields = [("x", "<f8"), ("y", "<f8"), ("z", "<f8"), ("red", "u1"), ("green", "u1"), ("blue", "u1")]
    records = np.empty(len(xyz_mm), dtype=np.dtype(fields))
    for axis, name in enumerate(("x", "y", "z")):
        records[name] = xyz_mm[:, axis]
    for axis, name in enumerate(("red", "green", "blue")):
        records[name] = colors[:, axis]
    frame = RGB_FRAME if camera_frame else "workcell B, millimeters"
    header = (
        f"ply\nformat binary_little_endian 1.0\ncomment {frame}\n"
        f"element vertex {len(records)}\n"
        "property double x\nproperty double y\nproperty double z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
    )
    with open(path, "wb") as stream:
        stream.write(header.encode("ascii"))
        records.tofile(stream)
