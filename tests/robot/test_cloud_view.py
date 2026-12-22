from itertools import product
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from viewpoint.gui.desktop.workstation.cloud_view import CloudView
from viewpoint.perception.cloud_geometry import OrbitView, OrthographicView

SIZE = (640, 480)
LOW = np.array([230.0, -150.0, 90.0])
HIGH = np.array([540.0, 120.0, 300.0])


class ProjectionTests(TestCase):
    def test_fit_keeps_scene_in_view_as_camera_orbits_the_same_target(self):
        view = OrbitView.fit(LOW, HIGH, SIZE)
        target = view.target.copy()
        corners = np.array(list(product(*zip(LOW, HIGH, strict=False))))
        for delta in ([0, 0], [200, 80], [-400, -120]):
            view.rotate(delta)
            pixels, _ = view.project(corners, SIZE)
            self.assertTrue(((pixels > 0) & (pixels < SIZE)).all())
            np.testing.assert_allclose(view.project(target[None], SIZE)[0][0], np.array(SIZE) / 2)
            np.testing.assert_array_equal(view.target, target)

    def test_perspective_zoom_keeps_the_point_under_cursor_and_enlarges_the_scene(self):
        view = OrbitView.fit(LOW, HIGH, SIZE)
        anchor, other = np.stack([LOW, HIGH])
        before, _ = view.project(np.stack([anchor, other]), SIZE)
        view.zoom(before[0], 1.3, SIZE)
        after, _ = view.project(np.stack([anchor, other]), SIZE)
        np.testing.assert_allclose(after[0], before[0], atol=1e-10)
        self.assertGreater(np.linalg.norm(after[1] - after[0]), np.linalg.norm(before[1] - before[0]))
        view.zoom(before[0], 1 / 1.3, SIZE)
        np.testing.assert_allclose(view.project(np.stack([anchor, other]), SIZE)[0], before)

    def test_drag_can_rotate_a_full_turn_vertically_and_horizontally(self):
        unit_drag = 90.0 / 0.38
        for delta in ((0, unit_drag), (unit_drag, 0)):
            view = OrbitView.fit(LOW, HIGH, SIZE)
            start = view.orientation.copy()
            for _ in range(2):
                view.rotate(delta)
            np.testing.assert_allclose(view.orientation[2], -start[2], atol=1e-12)
            for _ in range(2):
                view.rotate(delta)
            np.testing.assert_allclose(view.orientation, start, atol=1e-12)

    def test_orthographic_zoom_and_pan_keep_selection_in_workcell_mm(self):
        view = OrthographicView.fit(1, LOW, HIGH, SIZE)
        cursor = (470, 160)
        anchor = view.plane_at(cursor, SIZE)
        view.zoom(cursor, 2.0, SIZE)
        np.testing.assert_allclose(view.plane_at(cursor, SIZE), anchor)
        view.pan((23, -9), SIZE)
        np.testing.assert_allclose(view.plane_at((493, 151), SIZE), anchor)


class CloudInteractionTests(TestCase):
    def setUp(self):
        self.view = object.__new__(CloudView)
        self.view.scene = SimpleNamespace()
        self.view.axis = 1
        self.view.bounds = np.stack([LOW, HIGH])
        self.view.mode = "food"
        self.view.drawing_box = self.view.food_z_confirmed = False
        self.view.food_z_manual = False
        self.view.height_label_bounds = {}
        self.view.notice = ""
        self.view.views = {axis: OrthographicView(axis, np.zeros(2), 2.0, 2.0) for axis in (1, 2)}
        self.view.start = self.view.handle_drag = self.view.preview_end = None
        self.view.food = self.view.tray = self.view.tray_z = None
        self.view.changed = Mock()
        self.view.error = Mock()
        self.view.winfo_width = lambda: SIZE[0]
        self.view.winfo_height = lambda: SIZE[1]
        self.view.focus_set = self.view.delete = self.view.schedule_draw = Mock()
        self.view.configure = self.view.draw = self.view.create_rectangle = Mock()

    def drag(self, xyz, dx, dy):
        self.drag_from(self.view.pixels([xyz])[0], dx, dy)

    def drag_from(self, pixel, dx, dy):
        x, y = pixel
        self.view.press(SimpleNamespace(x=x, y=y))
        self.view.drag(SimpleNamespace(x=x + dx, y=y + dy))
        self.view.release(SimpleNamespace(x=x + dx, y=y + dy))

    def test_food_corner_resizes_xy_and_side_edge_adjusts_z(self):
        self.view.food = np.array([[-30.0, -20.0, 10.0], [30.0, 20.0, 35.0]])
        self.drag([30.0, 20.0, 0.0], 40, -10)
        np.testing.assert_allclose(self.view.food, [[-30, -20, 10], [50, 25, 35]])

        self.view.axis = 2
        self.drag([10.0, 0.0, 35.0], 0, -24)
        np.testing.assert_allclose(self.view.food, [[-30, -20, 10], [50, 25, 47]])
        self.view.changed.assert_called_with("food")

    def test_food_box_tool_draws_a_new_roi_even_starting_on_a_tray_handle(self):
        self.view.tray = np.array([[-45.0, -25.0], [45.0, -25.0], [45.0, 25.0], [-45.0, 25.0]])
        self.view.scene.xyz_mm = np.array([[5.0, 5.0, 10.0], [10.0, 7.0, 20.0], [30.0, 9.0, 50.0]])
        self.view.tool("food", new_box=True)
        self.drag([0.0, 0.0, 0.0], 40, -30)
        np.testing.assert_allclose(self.view.food[:, :2], [[0.0, 0.0], [20.0, 15.0]])
        np.testing.assert_allclose(self.view.food[:, 2], [10.5, 19.5])
        self.assertTrue(self.view.food_z_confirmed)
        self.assertFalse(self.view.drawing_box)
        self.view.changed.assert_called_once_with("food")

    def test_empty_food_selection_is_visible_and_accepts_manual_side_height(self):
        self.view.scene.xyz_mm = np.array([[30.0, 35.0, 10.0], [50.0, 55.0, 20.0]])
        self.view.bounds = np.stack([LOW, HIGH])
        self.view.tool("food", new_box=True)
        self.drag([0.0, 0.0, 0.0], 40, -30)
        np.testing.assert_allclose(self.view.food[:, :2], [[0.0, 0.0], [20.0, 15.0]])
        self.assertFalse(self.view.food_z_confirmed)
        self.view.error.assert_not_called()

        self.view.axis = 2
        self.view.tool("food")
        self.drag([10.0, 0.0, 90.0], 0, 20)
        np.testing.assert_allclose(self.view.food[:, 2], [80.0, 300.0])
        self.assertTrue(self.view.food_z_confirmed)

    def test_clicking_another_region_does_not_switch_the_active_tool(self):
        self.view.food = np.array([[-35.0, -20.0, 12.0], [35.0, 20.0, 40.0]])
        self.view.tray = np.array([[-65.0, -48.0], [65.0, -48.0], [65.0, 48.0], [-65.0, 48.0]])
        food, tray = self.view.food.copy(), self.view.tray.copy()
        self.view.tool("tray")
        self.drag([35.0, 20.0, 0.0], 25, -18)
        self.assertEqual(self.view.mode, "tray")
        np.testing.assert_array_equal(self.view.food, food)
        np.testing.assert_array_equal(self.view.tray, tray)
        self.view.changed.assert_not_called()

    def test_locking_roi_restores_unfinished_drag(self):
        self.view.food = np.array([[-35.0, -20.0, 12.0], [35.0, 20.0, 40.0]])
        food = self.view.food.copy()
        x, y = self.view.pixels([[35.0, 20.0, 0.0]])[0]
        self.view.press(SimpleNamespace(x=x, y=y))
        self.view.drag(SimpleNamespace(x=x + 25, y=y - 18))
        self.assertGreater(self.view.food[1, 0], food[1, 0])
        self.view.tool(None)
        self.view.release(SimpleNamespace(x=x + 25, y=y - 18))
        np.testing.assert_array_equal(self.view.food, food)
        self.view.changed.assert_not_called()

    def test_locked_orbit_rotates_without_editing_height(self):
        self.view.food = np.array([[310.0, -80.0, 140.0], [415.0, 55.0, 215.0]])
        self.view.axis = None
        orbit = OrbitView.fit(LOW, HIGH, SIZE)
        self.view.views[None] = orbit
        _, top_position = list(self.view.projected_handles())[1]
        food, orientation = self.view.food.copy(), orbit.orientation.copy()
        self.view.tool(None)
        self.assertEqual(list(self.view.projected_handles()), [])
        self.drag_from(top_position, 0.0, -30.0)
        np.testing.assert_array_equal(self.view.food, food)
        self.assertFalse(np.allclose(orientation, orbit.orientation))
        with patch("viewpoint.gui.desktop.workstation.cloud_view.simpledialog.askfloat") as prompt:
            self.view.edit_height_value(SimpleNamespace(x=top_position[0], y=top_position[1]))
        prompt.assert_not_called()
        self.view.changed.assert_not_called()

    def test_existing_food_box_remains_intact_when_dragging_away_from_side_handles(self):
        self.view.food = np.array([[-35.0, -20.0, 12.0], [35.0, 20.0, 40.0]])
        food = self.view.food.copy()
        self.view.axis = 2
        self.view.tool("food")
        self.drag([15.0, 0.0, 22.0], 24, -18)
        np.testing.assert_array_equal(self.view.food, food)
        self.view.changed.assert_not_called()

    def test_zoomed_in_food_box_accepts_valid_submillimeter_span(self):
        self.view.views[1] = OrthographicView(1, np.zeros(2), 20.0, 20.0)
        self.view.scene.xyz_mm = np.array([[0.05, 0.05, 12.0], [0.1, 0.1, 15.0]])
        self.view.tool("food", new_box=True)
        self.drag([0.0, 0.0, 0.0], 8, -8)
        np.testing.assert_allclose(self.view.food[:, :2], [[0.0, 0.0], [0.4, 0.4]])
        self.assertTrue(self.view.food_z_confirmed)

    def test_3d_height_handles_change_only_z_and_keep_manual_height(self):
        self.view.food = np.array([[310.0, -80.0, 140.0], [415.0, 55.0, 215.0]])
        self.view.scene.xyz_mm = np.array([[350.0, 10.0, 180.0], [350.0, 10.0, 220.0]])
        self.view.axis = None
        orbit = OrbitView.fit(LOW, HIGH, SIZE)
        self.view.views[None] = orbit
        xy = self.view.food[:, :2].copy()
        (_, _), (top, position) = list(self.view.projected_handles())
        delta = self.view.pixels([np.add(top.xyz, [0, 0, 25]), top.xyz])
        self.drag_from(position, *(delta[0] - delta[1]))
        np.testing.assert_allclose(self.view.food[:, 2], [140.0, 240.0])

        (bottom, position), (_, _) = list(self.view.projected_handles())
        delta = self.view.pixels([bottom.xyz - [0, 0, 12], bottom.xyz])
        self.drag_from(position, *(delta[0] - delta[1]))
        np.testing.assert_allclose(self.view.food[:, 2], [128.0, 240.0])
        np.testing.assert_allclose(self.view.food[:, :2], xy)
        self.view.set_tray_height(172.0)
        np.testing.assert_allclose(self.view.food[:, 2], [128.0, 240.0])
        self.view.changed.assert_called_with("food")

    def test_top_down_height_handles_can_be_picked_separately(self):
        self.view.food = np.array([[310.0, -80.0, 140.0], [415.0, 55.0, 215.0]])
        self.view.axis = None
        bounds = self.view.food
        self.view.views[None] = OrbitView.fit(*bounds, SIZE, orientation=np.eye(3))
        (bottom, bottom_pixel), (top, top_pixel) = list(self.view.projected_handles())
        self.assertIs(self.view.hit_handle(bottom_pixel).index, bottom.index)
        self.assertIs(self.view.hit_handle(top_pixel).index, top.index)
        self.drag_from(top_pixel, 0.0, -24.0)
        self.assertGreater(self.view.food[1, 2], 215.0)
        self.assertEqual(self.view.food[0, 2], 140.0)

    def test_thin_food_roi_can_be_shrunk_by_dragging_its_label(self):
        self.view.food = np.array([[0.2, -0.05, 0.1], [0.4, 0.05, 1.1]])
        self.view.axis = None
        self.view.views[None] = OrbitView.fit(*self.view.food, SIZE)
        (_, _), (top, top_pixel) = list(self.view.projected_handles())
        x, y = top_pixel
        self.view.height_label_bounds[1] = (x + 10, y - 10, x + 130, y + 10)
        label_pixel = x + 93, y
        self.assertEqual(self.view.hit_handle(label_pixel).index, 1)
        positions = self.view.pixels([top.xyz - [0.0, 0.0, 0.3], top.xyz])
        self.drag_from(label_pixel, *(positions[0] - positions[1]))
        np.testing.assert_allclose(self.view.food[:, 2], [0.1, 0.8])
        self.view.changed.assert_called_once_with("food")

    def test_vertical_label_drag_still_changes_z_when_axis_projects_horizontally(self):
        self.view.food = np.array([[10.0, 20.0, 0.1], [20.0, 40.0, 1.1]])
        self.view.axis = None
        self.view.views[None] = OrbitView.fit(
            *self.view.food,
            SIZE,
            orientation=np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
        )
        (_, _), (top, top_pixel) = list(self.view.projected_handles())
        self.drag_from(top_pixel, 0.0, -10.0)
        self.assertGreater(self.view.food[1, 2], top.xyz[2])
        self.view.changed.assert_called_once_with("food")

    def test_double_click_height_label_accepts_a_value_in_millimeters(self):
        self.view.food = np.array([[0.2, -0.05, 0.1], [0.4, 0.05, 1.1]])
        self.view.axis = None
        self.view.views[None] = OrbitView.fit(*self.view.food, SIZE)
        (_, _), (_, (x, y)) = list(self.view.projected_handles())
        self.view.height_label_bounds[1] = (x + 10, y - 10, x + 120, y + 10)
        with patch("viewpoint.gui.desktop.workstation.cloud_view.simpledialog.askfloat", return_value=0.45) as prompt:
            self.view.edit_height_value(SimpleNamespace(x=x + 90, y=y))
        self.assertEqual(prompt.call_args.kwargs["initialvalue"], 1.1)
        self.assertEqual(self.view.food[1, 2], 0.45)
        self.view.changed.assert_called_once_with("food")

    def test_food_automatic_height_uses_tray_plane_and_ignores_points_below_it(self):
        self.view.food = np.array([[-30.0, -20.0, -80.0], [30.0, 20.0, 35.0]])
        self.view.scene.xyz_mm = np.array([[0.0, 0.0, z] for z in [-100.0, -80.0, 10.0, 10.3, 30.0, 35.0]])
        self.view.set_tray_height(10.0)
        np.testing.assert_allclose(self.view.food[:, 2], [10.0, 34.95])
        self.assertTrue(self.view.food_z_confirmed)

    def test_rectangular_tray_edge_and_center_handle(self):
        self.view.mode = "tray"
        self.view.tray = np.array([[-45.0, -25.0], [45.0, -25.0], [45.0, 25.0], [-45.0, 25.0]])
        self.drag([45.0, 0.0, 0.0], 30, 0)
        np.testing.assert_allclose(self.view.tray, [[-45, -25], [60, -25], [60, 25], [-45, 25]])
        self.drag([7.5, 0.0, 0.0], 20, -12)
        np.testing.assert_allclose(self.view.tray, [[-35, -19], [70, -19], [70, 31], [-35, 31]])
        self.view.changed.assert_called_with("tray")

    def test_tray_box_creates_four_xy_corners_and_side_handle_changes_only_height(self):
        self.view.tool("tray", new_box=True)
        self.drag([60.0, 45.0, 0.0], -220, 170)
        np.testing.assert_allclose(self.view.tray, [[-50, -40], [60, -40], [60, 45], [-50, 45]])
        previous = self.view.tray.copy()

        self.view.axis = 2
        self.view.tool("height")
        self.view.tray_z = 52.0
        self.drag([self.view.tray[:, 0].mean(), 0.0, 52.0], 24, -16)
        self.assertEqual(self.view.tray_z, 60.0)
        np.testing.assert_allclose(self.view.tray, previous)
        self.view.changed.assert_called_with("tray_z")

    def test_raster_keeps_nearest_point_for_overlapping_depths(self):
        self.view.display_xyz = np.array([[0.0, 0.0, 50.0], [0.0, 0.0, 4.0]])
        self.view.display_colors = np.array([[255, 0, 0], [0, 0, 255]], dtype=np.uint8)
        raster = np.asarray(self.view.cloud_image(SIZE))
        np.testing.assert_array_equal(raster[SIZE[1] // 2, SIZE[0] // 2], [255, 0, 0])
