import copy
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from defusedxml import ElementTree as ET
from PIL import Image

from viewpoint import __version__
from viewpoint.acquisition.capture import inspect_capture, save_capture
from viewpoint.core import geometry as shared_geometry
from viewpoint.core.geometry import box_vertices, inv, look_at, project
from viewpoint.gui.desktop.app import SceneViewport
from viewpoint.planning import diversity as shared_diversity
from viewpoint.planning import feasibility as shared_feasibility
from viewpoint.planning import pose_generation as shared_sampling
from viewpoint.planning.pose_generation import look_at_pose
from viewpoint.simulation.config import ROOT, load_config, mount_transform, validate_config
from viewpoint.simulation.feasibility import check as feasibility_check
from viewpoint.simulation.feasibility import check_detailed
from viewpoint.simulation.motion import edge_free, path_free
from viewpoint.simulation.planner import candidate_pose, duplicate_reason, plan_view, run
from viewpoint.simulation.replay import replay
from viewpoint.simulation.world import World


class GeometryAndConfigTests(unittest.TestCase):
    def test_defaults_and_user_options(self):
        c = load_config()
        self.assertEqual(c["engine"], "mujoco")
        self.assertEqual(c["robot"]["model"], "myCobot Pro 630")
        self.assertEqual(c["postprocess"]["crop_mode"], "none")
        self.assertEqual(c["sampling"]["z_jitter_m"], 0)
        self.assertFalse(c["sampling"]["deduplicate_across_heights"])
        c["sampling"]["z_jitter_m"] = -0.01
        with self.assertRaises(ValueError):
            validate_config(c)

    def test_compact_override_and_expanded_config_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.json"
            path.write_text(
                json.dumps(
                    {
                        "extends": "default",
                        "sampling": {"heights_above_tray_m": [0.33], "target_per_height": 2},
                        "camera": {"rgb": {"fx": 340}},
                        "postprocess": {"crop_mode": "tray_roi"},
                    }
                )
            )
            cfg = load_config(path)
            self.assertEqual(cfg["camera"]["rgb"]["fx"], 340)
            self.assertEqual(cfg["camera"]["depth"], cfg["camera"]["rgb"])
            self.assertIsNot(cfg["camera"]["depth"], cfg["camera"]["rgb"])
            self.assertEqual(cfg["roi"]["tray_z_B_m"], 0.095)
            self.assertEqual(cfg["sampling"]["tray_min_ratio_by_height"], [0])
            self.assertEqual(cfg["sampling"]["target_per_height"], 2)
            self.assertEqual(cfg["sampling"]["max_attempts_per_height"], 180)
            self.assertEqual(cfg["postprocess"]["crop_mode"], "tray_roi")
            self.assertEqual(load_config()["camera"]["rgb"]["fx"], 327.52133178710938)
            self.assertNotIn("extends", cfg)
            self.assertNotIn("aligned_to_rgb", cfg["camera"])
            path.write_text(json.dumps(cfg))
            self.assertEqual(load_config(path), cfg)

    def test_simulation_uses_shared_viewpoint_algorithms(self):
        self.assertIs(candidate_pose, shared_sampling.candidate_pose)
        self.assertIs(look_at_pose, shared_sampling.look_at_pose)
        self.assertIs(project, shared_geometry.project)
        self.assertIs(duplicate_reason, shared_diversity.duplicate_reason)

        cfg = load_config()
        pose = look_at_pose(cfg, [0.35, 0, 0.455])
        expected, reason = shared_feasibility.check_detailed(cfg, pose, 1)
        self.assertIsNone(reason)
        expected.pop("depth_margin_px")
        self.assertEqual(check_detailed(cfg, pose, 1), (expected, None))
        expected.pop("food_z")
        self.assertEqual(feasibility_check(cfg, pose, 1), (expected, None))

    def test_look_at_and_mount_transform(self):
        T = look_at([0.35, 0, 0.45], [0.35, 0, 0.13], [0, 0, 1])
        m = mount_transform(load_config())
        np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-12)
        np.testing.assert_allclose((T @ inv(m)) @ m, T, atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(T[:3, :3]), 1)

    def test_bundled_urdf_and_srdf_are_parseable(self):
        # Upstream Pro 630 declares <?xml version="1.0.2"?>, which strict parsers
        # reject; the bundled copy is patched (assets/.../original.urdf keeps the
        # verbatim upstream file). This guards against re-vendoring the raw file.
        c = load_config()
        for key in ("urdf", "srdf"):
            self.assertIsNotNone(ET.parse(ROOT / c["robot"][key]).getroot())
        urdf = ET.parse(ROOT / c["robot"]["urdf"]).getroot()
        self.assertEqual(len(urdf.findall("link")), 7)  # base + link1..link6
        self.assertEqual(len(urdf.findall("joint")), 6)  # all revolute
        self.assertTrue(all(j.get("type") == "revolute" for j in urdf.findall("joint")))

    def test_unit_conversion_matches_robot_scale(self):
        info = json.loads((ROOT / "assets/mycobot_pro_630/mesh_conversion.json").read_text())
        self.assertEqual(len(info), 7)
        for entry in info:
            self.assertAlmostEqual(entry["unit_to_m"], 0.001)
            self.assertLess(max(entry["extent_m"]), 0.40)
            self.assertGreater(max(entry["extent_m"]), 0.05)

    def test_low_and_high_heights_are_rejected(self):
        c = load_config()
        center = (np.array(c["roi"]["food_min_B"]) + c["roi"]["food_max_B"]) / 2
        for h in [0.10, 0.65]:
            T = look_at([center[0], center[1], c["roi"]["tray_z_B_m"] + h], center)
            g, reason = feasibility_check(c, T, 0)
            self.assertIsNone(g)
            self.assertIsNotNone(reason)


class MuJoCoWorldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.world = World(cls.cfg)
        cls.T = look_at([0.35, 0.03, 0.455], [0.35, 0, 0.13])

    @classmethod
    def tearDownClass(cls):
        cls.world.close()

    def setUp(self):
        self.world.set_q(self.cfg["robot"]["home_q_rad"])

    def test_mujoco_fk_matches_official_urdf(self):
        w = self.world
        rng = np.random.default_rng(1)
        for q in [
            np.array(self.cfg["robot"]["home_q_rad"]),
            *rng.uniform(w.kin.lower + 0.02, w.kin.upper - 0.02, (4, 6)),
        ]:
            w.set_q(q)
            np.testing.assert_allclose(w.flange_pose(), w.kin.fk(q), atol=1e-9)
            np.testing.assert_allclose(w.camera_pose(), w.flange_pose() @ w.mount, atol=1e-9)

    def test_rgb_depth_and_segmentation_are_aligned(self):
        w = self.world
        T = look_at([0.35, 0, 0.455], [0.35, 0, 0.13])
        rgb, z, ids = w.render(T)
        self.assertEqual(rgb.shape, (360, 640, 3))
        self.assertEqual(z.shape, ids.shape)
        self.assertAlmostEqual(float(z[180, 320]), 0.36, places=4)
        self.assertTrue(all((ids == body).sum() > 100 for body in w.food_ids))

    def test_capture_and_replay_publish_the_saved_view(self):
        cfg = copy.deepcopy(self.cfg)
        sampling = cfg["sampling"]
        sampling["heights_above_tray_m"] = sampling["heights_above_tray_m"][:1]
        sampling["tray_min_ratio_by_height"] = sampling["tray_min_ratio_by_height"][:1]
        sampling["target_per_height"] = 1
        captured, replayed = [], []
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)

            def on_capture(record, rgb):
                view_id = record["id"]
                with Image.open(folder / view_id / "rgb.png") as saved:
                    np.testing.assert_array_equal(rgb, np.asarray(saved))
                self.assertIn(view_id, (folder / "candidates.jsonl").read_text())
                captured.append(view_id)

            with World(cfg) as world:
                summary = run(world, folder, on_capture=on_capture)
            self.assertTrue(summary["complete"])
            report = (folder / "report.html").read_text(encoding="utf-8")
            self.assertIn(f"MUJOCO SIMULATION {__version__}", report)
            viewport = SceneViewport(Mock(), Mock(), Mock())
            try:
                with (
                    patch("viewpoint.gui.desktop.widgets._show_image") as show,
                    patch("viewpoint.simulation.replay.time.sleep"),
                ):
                    replay(
                        folder,
                        speed=8,
                        controls=False,
                        hold_open=False,
                        viewer_factory=viewport.attach,
                        on_view=lambda view: replayed.append(view["id"]),
                    )
                    self.assertTrue(show.called)
            finally:
                viewport.close()
            self.assertEqual(len(captured), 1)
            self.assertEqual(replayed, captured)

    def test_embedded_workcell_view_renders_and_moves_camera(self):
        viewport = SceneViewport(Mock(), Mock(), Mock())
        viewport.image.winfo_height.return_value = 480
        try:
            with patch("viewpoint.gui.desktop.widgets._show_image") as show:
                with World(self.cfg, gui=True, viewer_factory=viewport.attach) as world:
                    self.assertIs(world.viewer, viewport)
                    first_image = np.asarray(show.call_args.args[1])
                    self.assertEqual(first_image.shape, (480, 720, 3))
                    q = world.q
                    viewport._set_pointer(SimpleNamespace(x=100, y=100))
                    viewport._drag(SimpleNamespace(x=125, y=110), pan=False)
                    self.assertFalse(np.array_equal(first_image, show.call_args.args[1]))
                    distance = viewport.cam.distance
                    viewport._zoom(1)
                    self.assertLess(viewport.cam.distance, distance)
                    np.testing.assert_array_equal(world.q, q)
                self.assertTrue(viewport.is_running())
                viewport.sync(force=True)
        finally:
            viewport.close()
        self.assertFalse(viewport.is_running())

    def test_off_center_camera_intrinsics(self):
        w = self.world
        c = copy.deepcopy(self.cfg["camera"]["rgb"])
        c.update(cx=280.0, cy=155.0)
        T = look_at([0.35, 0, 0.455], [0.35, 0, 0.13])
        _, _, ids = w.render(T, c)
        f = self.cfg["scene"]["foods"][2]
        half = np.array(f["size_m"]) / 2
        center = np.array(f["position_B_m"])
        uv, _ = project(box_vertices(center - half, center + half), T, c)
        ys, xs = np.where(ids == w.food_ids[2])
        actual = np.array([xs.min(), ys.min(), xs.max(), ys.max()])
        expected = np.r_[uv.min(0), uv.max(0)]
        np.testing.assert_allclose(actual, expected, atol=1.2)

    def test_isolated_food_silhouettes(self):
        w = self.world
        _, _, ids = w.render(self.T)
        reference = w.isolated_food_masks(self.T)
        for body, mask in zip(w.food_ids, reference, strict=False):
            self.assertGreater(mask.sum(), 100)
            self.assertLessEqual((ids == body).sum(), mask.sum())
        self.assertTrue(all(w.model.geom_group[g] == 2 for g in w.food_geoms))

    def test_default_crop_disabled_and_optional_crop_exact(self):
        w = self.world
        cap = inspect_capture(w, self.T)
        g, err = feasibility_check(self.cfg, self.T, 1)
        self.assertIsNone(err)
        with tempfile.TemporaryDirectory() as tmp:
            none = Path(tmp) / "none"
            meta = save_capture(none, cap, {}, g, self.cfg)
            self.assertFalse((none / "crop_rgb.png").exists())
            self.assertIsNone(meta["crop_bbox_xyxy"])
            cfg = copy.deepcopy(self.cfg)
            cfg["postprocess"]["crop_mode"] = "tray_roi"
            derived = Path(tmp) / "derived"
            meta = save_capture(derived, cap, {}, g, cfg)
            x0, y0, x1, y1 = meta["crop_bbox_xyxy"]
            for name in ["rgb", "depth_mm", "instance", "food_mask"]:
                original = np.array(Image.open(derived / (name + ".png")))
                crop = np.array(Image.open(derived / ("crop_" + name + ".png")))
                np.testing.assert_array_equal(crop, original[y0:y1, x0:x1])
            self.assertAlmostEqual(meta["K_crop"]["cx"], cfg["camera"]["rgb"]["cx"] - x0)

    def test_position_servos_settle_using_physics_steps(self):
        w = self.world
        a = w.q
        b = a.copy()
        b[0] += 0.03
        self.assertTrue(edge_free(w, a, b))
        w.set_q(a)
        result = w.execute([a.tolist(), b.tolist()])
        self.assertGreater(result["physics_steps"], 0)
        self.assertLess(result["arrived_joint_error_rad"], self.cfg["motion"]["settle_joint_error_rad"])
        self.assertLess(result["arrived_joint_velocity_rad_s"], self.cfg["motion"]["settle_velocity_rad_s"])
        np.testing.assert_allclose(w.camera_pose(), w.kin.fk(w.q) @ w.mount, atol=1e-9)

    def test_plan_view_uses_explicit_start_without_executing(self):
        w = self.world
        q_start = w.q
        q_start[0] += 0.03
        # The calibrated 640x360 mount and field of view make several synthetic
        # layer-0 poses either clip the Food ROI or leave under 10 mm to link4;
        # this layer-1 pose is a reachable, clearance-safe reference.
        layer = 1
        height = self.cfg["roi"]["tray_z_B_m"] + self.cfg["sampling"]["heights_above_tray_m"][layer]
        target = look_at_pose(self.cfg, [0.36, 0.03, height])
        time_before = w.data.time

        result, reason, details = plan_view(
            w, q_start, target, layer, np.random.default_rng(0), np.random.default_rng(1)
        )

        self.assertIsNone(reason, details)
        np.testing.assert_array_equal(result.path_q_rad[0], q_start)
        np.testing.assert_array_equal(result.path_q_rad[-1], result.q_target_rad)
        self.assertTrue(path_free(w, result.path_q_rad))
        self.assertEqual(w.data.time, time_before)

        q_start[0] = w.kin.upper[0] + 0.1
        result, reason, details = plan_view(w, q_start, target, 0, np.random.default_rng(0), np.random.default_rng(1))
        self.assertIsNone(result)
        self.assertEqual(reason, "invalid_start")
        self.assertEqual(details["collision_detail"], "joint_limit")

    def test_fixed_obstacle_changes_feasibility(self):
        # Any reachable, collision-free pose will do. Search for one instead of
        # assuming a fixed pose stays inside the workspace - moving the robot
        # base changes reach, and this test is about obstacles, not about reach.
        seed = np.array(self.cfg["robot"]["home_q_rad"])
        rng = np.random.default_rng(0)
        q = None
        for eye in ([0.35, 0.03, 0.455], [0.35, 0, 0.42], [0.33, 0.02, 0.40], [0.35, 0, 0.38], [0.32, 0, 0.36]):
            T = look_at(eye, [0.35, 0, 0.13])
            for cand, _ in self.world.kin.solve(T @ inv(self.world.mount), seed, rng, self.cfg["robot"]):
                if self.world.collision(cand) is None:
                    q = cand
                    break
            if q is not None:
                break
        self.assertIsNotNone(q, "no reachable collision-free pose found for the fixture test")
        self.world.set_q(q)
        location = self.world.data.xpos[self.world.model.body("camera_housing").id].copy().tolist()
        c = copy.deepcopy(self.cfg)
        c["scene"]["obstacles"].append(dict(name="fixture_obstacle", position_B_m=location, size_m=[0.06, 0.06, 0.06]))
        with World(c) as obstructed:
            self.assertIn("fixture_obstacle", obstructed.collision(q))

    def test_oven_top_is_open(self):
        self.assertFalse(any("roof" in (self.world.model.geom(i).name or "") for i in range(self.world.model.ngeom)))


class PathTests(unittest.TestCase):
    def test_safe_endpoints_do_not_prove_the_edge_safe(self):
        # The edge sweeps joint2, not joint1. With the wrist folded back towards
        # the base, a joint1 rotation barely translates the camera housing, so a
        # mid-edge obstacle large enough to block the edge also ends up inside
        # the collision margin at the endpoints. Shoulder pitch moves the wrist
        # far enough that both endpoints stay clear.
        c = load_config()
        c["scene"]["oven"]["enabled"] = False
        c["scene"]["foods"] = []
        with World(c) as w:
            a = w.q.copy()
            b = a.copy()
            b[1] += 0.8
            w.set_q((a + b) / 2)
            location = w.data.xpos[w.model.body("camera_housing").id].copy().tolist()
        c["scene"]["obstacles"].append(dict(name="mid_edge_obstacle", position_B_m=location, size_m=[0.03, 0.03, 0.03]))
        with World(c) as w:
            self.assertIsNone(w.collision(a))
            self.assertIsNone(w.collision(b))
            self.assertFalse(edge_free(w, a, b))
