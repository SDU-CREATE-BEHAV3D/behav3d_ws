"""Scene insertion changes raycasts while retaining DDS and portable states."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

import numpy as np
import open3d as o3d

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.session import Session
from workbench.placement import placement_matrix, placement_components, placement_transform
from workbench.state import save_state, load_state
from lib_scalar.compute_phi_mask import make_scan_scene, query_scan_z_with_vertical_rays

PARAMETERS = replace(Parameters(), width_mm=32, height_mm=12, count=3,
                     source_separation_mm=32, endpoint_separation_mm=32, normal_continuity=False)
VIEW = dict(display=asdict(DisplayOptions()), camera=dict(position=(1, -2, 1),
    focal_point=(0, 0, 0), up=(0, 0, 1), parallel_scale=0.4,
    parallel_projection=True, view_angle=30))


class SceneMeshTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=APP / "workbench/.cache/tmp")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.paths = dict(data_root=ROOT, output_root=self.root / "sessions")

    def session(self):
        return Session(**self.paths,
            field_path=ROOT / "mesh/fields/field_state_centered_30_subdiv1.npz",
            original_path=ROOT / "mesh/fields/field_state_centered_30.npz",
            scan_path=ROOT / "mesh/ScanMesh_simple_centered_30.stl", scan_yaw=0,
            options=SimulationOptions(voxel_mm=6, surface_step=1, checkpoint_every=0))

    def box(self, name="insert.stl", top=-140, millimeters=True):
        mesh = o3d.geometry.TriangleMesh.create_box(width=360, height=100, depth=5)
        mesh.translate((-180, 780, top - 5))
        if not millimeters:
            mesh.scale(0.001, center=(0, 0, 0))
        mesh.compute_vertex_normals()
        path = self.root / name
        self.assertTrue(o3d.io.write_triangle_mesh(str(path), mesh))
        return path

    def height(self, session, x=0, y=0.83):
        scene, top = make_scan_scene(session.current_scan)
        heights, hits = query_scan_z_with_vertical_rays(scene, np.array([[x, y, 0.]]), top)
        self.assertTrue(hits[0])
        return heights[0]

    def test_uniform_scale_changes_raycast_and_survives_state_and_clear_beads(self):
        s = self.session()
        s.accept(s.prepare(PARAMETERS).token)
        field = s.result.implicit_field.copy()
        s.add_scene_mesh(self.box())
        from workbench.scene_inputs import load_scene_mesh
        mesh = load_scene_mesh(s.scene_meshes[0]["path"], .001)
        vertices = np.asarray(mesh.vertices)
        matrix = placement_matrix(vertices, (0, 0, 20), (0, 0, 0), 2.)
        s.move_scene_mesh(0, matrix)
        self.assertAlmostEqual(self.height(s), -.1175, delta=.00015)
        np.testing.assert_array_equal(s.result.implicit_field, field)
        xyz, angles, scale = placement_components(vertices, matrix)
        np.testing.assert_allclose(xyz, [0, 0, 20])
        np.testing.assert_allclose(angles, 0)
        np.testing.assert_allclose(scale, 2.)
        state = self.root / "scaled.b3dstate"
        save_state(s, state, PARAMETERS, VIEW)
        loaded, _, _ = load_state(state, self.paths)
        self.assertAlmostEqual(self.height(loaded), -.1175, delta=.00015)
        cleared = loaded.without_beads()
        np.testing.assert_array_equal(cleared.scene_meshes[0]["transform"], matrix)
        self.assertAlmostEqual(self.height(cleared), -.1175, delta=.00015)
        shear = np.eye(4)
        shear[0, 1] = .2
        for invalid in (shear, np.diag([-1., -1, -1, 1]), np.diag([0., 0, 0, 1])):
            with self.assertRaises(ValueError):
                placement_transform(invalid)

    def test_nonuniform_scale_with_rotation_preserves_axes_and_updates_raycast(self):
        s = self.session()
        s.add_scene_mesh(self.box())
        from workbench.scene_inputs import load_scene_mesh
        mesh = load_scene_mesh(s.scene_meshes[0]["path"], .001)
        vertices = np.asarray(mesh.vertices)
        matrix = placement_matrix(vertices, (0, 0, 20), (0, 0, 22), [1.2, .7, 3.])
        xyz, angles, scale = placement_components(vertices, matrix)
        np.testing.assert_allclose(xyz, [0, 0, 20], atol=1e-12)
        np.testing.assert_allclose(angles, [0, 0, 22])
        np.testing.assert_allclose(scale, [1.2, .7, 3.])
        np.testing.assert_allclose(placement_matrix(vertices, xyz, angles, scale), matrix)
        s.move_scene_mesh(0, matrix)
        self.assertAlmostEqual(self.height(s), -.115, delta=.00015)
        state = self.root / "nonuniform.b3dstate"
        save_state(s, state, PARAMETERS, VIEW)
        loaded, _, _ = load_state(state, self.paths)
        np.testing.assert_allclose(loaded.scene_meshes[0]["transform"], matrix)
        self.assertAlmostEqual(self.height(loaded.without_beads()), -.115, delta=.00015)

    def test_clear_beads_keeps_scene_goal_and_held_field_in_a_new_run(self):
        s = self.session()
        parameters = replace(PARAMETERS, mode="contour_heat_lift", orientation_auto_update=False)
        s.accept(s.prepare(parameters).token)
        s.add_scene_mesh(self.box())
        matrix = np.eye(4)
        matrix[:3, 3] = [.005, 0, .01]
        s.move_scene_mesh(0, matrix)
        old_history = (s.output / "history.jsonl").read_bytes()
        old_yaml = s.target_history.path.read_bytes()
        old_height = self.height(s)
        restarted = s.without_beads()
        self.assertNotEqual(restarted.output, s.output)
        self.assertEqual(restarted.revision, 0)
        self.assertEqual(restarted.history, [])
        self.assertEqual(restarted.target_history.count, 0)
        self.assertIsNone(restarted.result)
        self.assertIsNone(restarted.simulator)
        self.assertTrue(restarted.surface.is_empty)
        self.assertEqual(restarted.field_path, s.field_path)
        self.assertEqual(restarted.scan_path, s.scan_path)
        self.assertEqual(restarted.options, s.options)
        np.testing.assert_array_equal(np.asarray(restarted.current_scan.vertices), np.asarray(s.base.vertices))
        self.assertAlmostEqual(self.height(restarted), old_height)
        self.assertEqual(len(restarted.scene_meshes), 1)
        self.assertEqual(restarted.scene_meshes[0]["added_after_cycle"], 0)
        self.assertEqual(restarted.scene_meshes[0]["moved_after_cycle"], 0)
        np.testing.assert_array_equal(restarted.scene_meshes[0]["transform"], matrix)
        self.assertTrue(Path(restarted.scene_meshes[0]["path"]).is_relative_to(restarted.output))
        np.testing.assert_array_equal(restarted.held_orientation.vectors, s.held_orientation.vectors)
        version = s.held_orientation_metadata["field_version"]
        preview = restarted.prepare(parameters)
        self.assertEqual(preview.input_metadata["orientation"]["field_version"], version)
        state = self.root / "cleared.b3dstate"
        save_state(restarted, state, parameters, VIEW)
        loaded, saved, _ = load_state(state, self.paths)
        self.assertEqual(loaded.revision, 0)
        self.assertEqual(saved, parameters)
        self.assertEqual(len(loaded.scene_meshes), 1)
        np.testing.assert_array_equal(loaded.held_orientation.vectors, restarted.held_orientation.vectors)
        restarted.accept(preview.token)
        self.assertEqual(restarted.revision, 1)
        self.assertGreater(restarted.target_history.count, 0)
        self.assertEqual((s.output / "history.jsonl").read_bytes(), old_history)
        self.assertEqual(s.target_history.path.read_bytes(), old_yaml)

    def test_insert_after_cycle_preserves_dds_and_invalidates_cached_preview(self):
        s = self.session()
        first = s.prepare(PARAMETERS)
        self.assertGreater(first.targets.count, 0)
        s.accept(first.token)
        old = s.prepare(PARAMETERS, include_phantom=True)
        field = s.result.implicit_field.copy()
        simulator, result, surface = s.simulator, s.result, s.surface
        target_yaml = s.target_history.path.read_bytes()
        builds = s.geometry_builds
        before = self.height(s)
        added = self.box()
        info = s.add_scene_mesh(added)
        self.assertEqual(info["added_after_cycle"], 1)
        self.assertEqual(s.revision, 1)
        self.assertIs(s.simulator, simulator)
        self.assertIs(s.result, result)
        self.assertIs(s.surface, surface)
        np.testing.assert_array_equal(field, s.result.implicit_field)
        self.assertEqual(s.target_history.path.read_bytes(), target_yaml)
        self.assertIsNone(s.preview)
        self.assertIsNone(s.phantom_cache)
        self.assertGreater(self.height(s), before + 0.015)
        self.assertAlmostEqual(self.height(s), -0.140, delta=0.00015)
        with self.assertRaises(ValueError):
            s.accept(old.token)
        new = s.prepare(PARAMETERS)
        self.assertEqual(s.geometry_builds, builds + 1)
        self.assertFalse(new.geometry_cached)
        self.assertGreater(np.max(np.abs(new.pose.phi - old.pose.phi)), .015)
        self.assertEqual(new.input_metadata["scene_meshes"][0]["added_after_cycle"], 1)
        self.assertGreater(new.targets.count, 0)
        with patch("dds.simulator.accumulate_field", side_effect=AssertionError("No historical replay")):
            s.accept(new.token)
        self.assertEqual(s.revision, 2)
        self.assertAlmostEqual(self.height(s, x=0.16), -0.140, delta=0.00015)
        exported = s.export()
        mesh = o3d.io.read_triangle_mesh(str(exported / "scan_with_dds_proxy.ply"))
        self.assertEqual(len(mesh.triangles), len(s.current_scan.triangles))
        self.assertEqual(len(json.loads((exported / "scene_meshes.json").read_text())), 1)

    def test_state_retains_multiple_meshes_after_source_removal_and_can_continue(self):
        s = self.session()
        a = self.box()
        s.add_scene_mesh(a)
        s.accept(s.prepare(PARAMETERS).token)
        b = self.box("meters.stl", top=-100, millimeters=False)
        s.add_scene_mesh(b, scale=1.0)
        before = s.prepare(PARAMETERS)
        archive = save_state(s, self.root / "scene.b3dstate", PARAMETERS, VIEW)
        with zipfile.ZipFile(archive) as bundle:
            metadata = json.loads(bundle.read("state.json"))
            self.assertEqual(len(metadata["scene_meshes"]), 2)
            self.assertEqual(bundle.namelist().count("dds.npz"), 1)
        a.unlink()
        b.unlink()
        restored, parameters, view = load_state(archive, self.paths)
        self.assertEqual(len(restored.scene_meshes), 2)
        self.assertEqual(view["camera"]["parallel_scale"], .4)
        self.assertAlmostEqual(self.height(restored), -0.100, delta=.00015)
        self.assertTrue(all(Path(item["path"]).is_file() for item in restored.scene_meshes))
        for record in restored.history:
            for mesh in record["inputs"]["scene_meshes"]:
                self.assertTrue((restored.output / mesh["path"]).is_file())
        np.testing.assert_array_equal(s.result.implicit_field, restored.result.implicit_field)
        after = restored.prepare(parameters)
        np.testing.assert_allclose(before.pose.phi, after.pose.phi)
        np.testing.assert_allclose(before.targets.end_points, after.targets.end_points)
        restored.accept(after.token)
        self.assertEqual(restored.revision, 2)
        self.assertAlmostEqual(self.height(restored, x=.16), -.1, delta=.00015)
        save_state(restored, self.root / "again.b3dstate", parameters, VIEW)

    def test_zero_cycle_state_deduplicates_input_and_rejects_bad_import_without_mutation(self):
        s = self.session()
        original = s.prepare(PARAMETERS)
        path = self.box()
        for scale in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                s.add_scene_mesh(path, scale=scale)
            self.assertIs(s.preview, original)
            self.assertFalse(s.scene_meshes)
        invalid = self.root / "invalid.stl"
        invalid.write_text("Not a triangle mesh")
        with self.assertRaises(ValueError):
            s.add_scene_mesh(invalid)
        self.assertIs(s.preview, original)
        s.add_scene_mesh(path)
        s.add_scene_mesh(path)
        self.assertEqual(len(list((s.output / "inputs").glob("scene-*.stl"))), 1)
        archive = save_state(s, self.root / "empty.b3dstate", PARAMETERS, VIEW)
        with zipfile.ZipFile(archive) as bundle:
            self.assertEqual(len([p for p in bundle.namelist() if p.endswith(".stl")]), 2)
        restored, _, _ = load_state(archive, self.paths)
        self.assertEqual(restored.revision, 0)
        self.assertIsNone(restored.simulator)
        self.assertEqual(len(restored.scene_meshes), 2)
        self.assertAlmostEqual(self.height(restored), -.14, delta=.00015)

    def test_move_updates_raycast_without_ghosts_and_survives_state_restore(self):
        s = self.session()
        s.accept(s.prepare(PARAMETERS).token)
        source = self.box()
        s.add_scene_mesh(source)
        preview = s.prepare(PARAMETERS)
        simulator, result, surface = s.simulator, s.result, s.surface
        history = s.target_history.path.read_bytes()
        transform = np.eye(4)
        transform[2, 3] = .02
        s.move_scene_mesh(0, transform)
        self.assertIs(s.simulator, simulator)
        self.assertIs(s.result, result)
        self.assertIs(s.surface, surface)
        self.assertEqual(s.revision, 1)
        self.assertEqual(s.target_history.path.read_bytes(), history)
        self.assertAlmostEqual(self.height(s, x=.16), -.12, delta=.00015)
        with self.assertRaises(ValueError):
            s.accept(preview.token)
        manifest = (s.output / "scene_meshes.json").read_bytes()
        with self.assertRaises(ValueError):
            s.move_scene_mesh(0, np.eye(4) + np.array([[0, .2, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]]))
        self.assertEqual((s.output / "scene_meshes.json").read_bytes(), manifest)
        state = save_state(s, self.root / "moved.b3dstate", PARAMETERS, VIEW)
        source.unlink()
        restored, _, _ = load_state(state, self.paths)
        self.assertAlmostEqual(self.height(restored, x=.16), -.12, delta=.00015)
        np.testing.assert_array_equal(restored.scene_meshes[0]["transform"], transform)
        np.testing.assert_array_equal(restored.result.implicit_field, result.implicit_field)
        shifted = transform.copy()
        shifted[0, 3] = 1.
        restored.move_scene_mesh(0, shifted)
        self.assertLess(self.height(restored, x=.16), -.15, "Old mesh placement must be removed")
        self.assertGreater(restored.prepare(PARAMETERS).targets.count, 0)
        # A newly imported object retains its own independent placement.
        restored.add_scene_mesh(self.box("second.stl", top=-130))
        restored.move_scene_mesh(0, np.eye(4))
        self.assertAlmostEqual(self.height(restored, x=.16), -.13, delta=.00015)
        self.assertEqual(len(restored.scene_meshes), 2)


if __name__ == "__main__":
    unittest.main()
