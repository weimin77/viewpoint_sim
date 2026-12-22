"""Point-cloud parsing and viewport geometry error paths."""

import numpy as np
import pytest

from viewpoint.perception import cloud_geometry, cloud_io

PCD = b"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 2\nHEIGHT 2\nPOINTS 4\nDATA "


def test_read_cloud_validates_extension_units_and_point_count(tmp_path):
    path = tmp_path / "cloud.xyz"
    path.write_text("")
    with pytest.raises(ValueError, match=r"\.pcd or \.ply"):
        cloud_io.read_cloud(path, "mm")
    ply = tmp_path / "cloud.ply"
    cloud_io.write_ply(ply, np.ones((4, 3)), np.zeros((4, 3), dtype=np.uint8))
    with pytest.raises(ValueError, match="mm or m"):
        cloud_io.read_cloud(ply, "cm")
    tiny = tmp_path / "tiny.ply"
    cloud_io.write_ply(tiny, np.ones((2, 3)), np.zeros((2, 3), dtype=np.uint8))
    with pytest.raises(ValueError, match="fewer than four"):
        cloud_io.read_cloud(tiny, "mm")


def test_ply_without_colors_uses_default_and_skips_extra_ascii_elements(tmp_path):
    header = (
        "ply\nformat ascii 1.0\nelement comment 1\nelement vertex 4\n"
        "property float x\nproperty float y\nproperty float z\n"
        "element face 1\nproperty list uchar int indices\nend_header\n"
    )
    rows = "ignored\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n3 0 1 2\n"
    path = tmp_path / "plain.ply"
    path.write_text(header + rows)
    xyz, colors = cloud_io.read_cloud(path, "mm")
    np.testing.assert_allclose(xyz[:3], [[0, 0, 0], [1, 0, 0], [0, 1, 0]])
    np.testing.assert_array_equal(colors[0], [139, 163, 190])


def test_ply_camera_frame_and_ascii_shape_errors(tmp_path):
    header = (
        "ply\nformat ascii 1.0\ncomment RGB optical frame, millimeters\n"
        "element vertex 4\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
    )
    path = tmp_path / "camera.ply"
    path.write_text(header + "0 0 0\n1 0 0\n0 1 0\n0 0 1\n")
    with pytest.raises(ValueError, match="T_B_cloud"):
        cloud_io.read_cloud(path, "mm", allow_camera_frame=False)
    mismatch = tmp_path / "mismatch.ply"
    mismatch.write_text(header.replace("float z", "float z\nproperty float extra") + "0 0 0\n1 0 0\n0 1 0\n0 0 1\n")
    with pytest.raises(ValueError, match="does not match"):
        cloud_io.read_cloud(mismatch, "mm")


def test_pcd_ascii_and_float_colors_are_scaled(tmp_path):
    header = (
        "FIELDS x y z r g b\nSIZE 4 4 4 4 4 4\nTYPE F F F F F F\n"
        "COUNT 1 1 1 1 1 1\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA ascii\n"
    )
    body = "0 0 0 1 0 0\n1 0 0 0 1 0\n0 1 0 0 0 1\n0 0 1 0.5 0.5 0.5\n"
    path = tmp_path / "colors.pcd"
    path.write_text(header + body)
    xyz, colors = cloud_io.read_cloud(path, "m")
    np.testing.assert_allclose(xyz, [[0, 0, 0], [1000, 0, 0], [0, 1000, 0], [0, 0, 1000]])
    np.testing.assert_array_equal(colors, [[255, 0, 0], [0, 255, 0], [0, 0, 255], [127, 127, 127]])


def test_pcd_without_colors_and_invalid_xyz_count(tmp_path):
    plain = tmp_path / "plain.pcd"
    plain.write_bytes(PCD + b"ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n")
    xyz, colors = cloud_io.read_cloud(plain, "mm")
    assert xyz.shape == (4, 3) and colors.shape == (4, 3)
    multi = tmp_path / "multi.pcd"
    header = "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 2 1 1\nWIDTH 2\nHEIGHT 2\nPOINTS 4\nDATA ascii\n"
    multi.write_text(header + "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n")
    with pytest.raises(ValueError, match=r"(?i)could not read"):
        cloud_io.read_cloud(multi, "mm")


def test_orbit_projection_handles_points_behind_camera_and_height_limits():
    view = cloud_geometry.OrbitView.fit(np.array([0.0, 0.0, 0.0]), np.array([1.0, 1.0, 1.0]), (100, 100))
    behind = view.target + view.orientation[2] * (view.distance + 1.0)
    projected, depth = view.project(np.array([view.target, behind]), (100, 100))
    assert np.isfinite(projected[0]).all() and np.isnan(projected[1]).all()
    assert depth[0] > 0 and depth[1] < 0
    assert np.isfinite(view.vertical_drag(view.target, np.array([0.0, 1.0]), (100, 100)))
    view.orientation = np.array([[0.8, 0.0, 0.6], [0.0, 1.0, 0.0], [-0.6, 0.0, 0.8]])
    point = view.target + view.orientation[0] * 0.4
    height = view.vertical_drag(point, np.array([-1e6, 0.0]), (100, 100))
    assert np.isfinite(height)
    edge = view.vertical_drag(
        view.target + view.orientation[2] * (view.distance - 0.001), np.array([0.0, 10.0]), (100, 100)
    )
    assert np.isfinite(edge)
    assert view.magnification == pytest.approx(1.0)


def test_height_estimate_and_tray_corner_ordering():
    assert cloud_geometry.estimate_food_height(np.array([]), 0.0) is None
    low, high = cloud_geometry.estimate_food_height(np.array([1.0, 2.0, 3.0, 4.0]), None)
    assert (low, high) == pytest.approx((1.15, 3.85))
    assert cloud_geometry.estimate_food_height(np.array([1.0, 2.0]), 5.0) is None
    assert cloud_geometry.estimate_food_height(np.array([5.0, 6.0]), 1.0) == pytest.approx((1.0, 5.99))
    with pytest.raises(ValueError, match="four tray corners"):
        cloud_geometry.ordered_tray_corners(np.zeros((3, 2)))
    with pytest.raises(ValueError, match="convex outline"):
        cloud_geometry.ordered_tray_corners(np.array([[0, 0], [2, 0], [2, 2], [1, 0.5]]))
    ordered = cloud_geometry.ordered_tray_corners(np.array([[0, 0], [1, 0], [1, 1], [0, 1]]))
    assert ordered.shape == (4, 2)
