"""Field editor round trips, solver reuse and integration with accepted DDS."""
from dataclasses import asdict, replace
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import open3d as o3d

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.field_draft import FieldDraft, placement_matrix
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.session import Session
from workbench.state import save_state, load_state


def grid():
    vertices = np.array([(x, .83, z) for z in np.linspace(-.18, .12, 8)
                         for x in np.linspace(-.10, .10, 7)])
    faces = []
    for z in range(7):
        for x in range(6):
            a = z * 7 + x
            faces.extend(((a, a + 1, a + 8), (a, a + 8, a + 7)))
    return vertices, np.array(faces, dtype=np.int32)


SCENE = (np.array([[-.3, .5, -.16], [.3, .5, -.16], [.3, 1.1, -.16], [-.3, 1.1, -.16]]),
         np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32))
VIEW = dict(display=asdict(DisplayOptions()), camera=dict(position=(1, -2, 1),
    focal_point=(0, 0, 0), up=(0, 0, 1), parallel_scale=.4, parallel_projection=True, view_angle=30))


class FieldEditorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=APP / "workbench/.cache/tmp")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def test_uniform_scale_keeps_heat_and_round_trips_world_distances(self):
        draft = FieldDraft(*grid())
        draft.seeds = set(range(7))
        heat = draft.calculate().copy()
        distances = draft.distance.copy()
        draft.transform = placement_matrix(draft.vertices, (3, 0, 1), (0, 0, 10), 1.3)
        np.testing.assert_allclose(np.linalg.norm(draft.gradient(), axis=1), 1)
        path = draft.save(self.root / "scaled.npz", *SCENE)
        with np.load(path) as data:
            np.testing.assert_allclose(data["heat_dist"], distances * 1.3)
        loaded = FieldDraft.from_field(path)
        np.testing.assert_allclose(loaded.world_vertices, draft.world_vertices)
        np.testing.assert_allclose(loaded.distance, distances)
        np.testing.assert_array_equal(loaded.heat, heat)

    def test_nonuniform_scale_invalidates_heat_and_solves_the_changed_metric(self):
        draft = FieldDraft(*grid())
        draft.seeds = {0}
        original = draft.calculate(1.).copy()
        solver = draft._solver
        draft.transform = placement_matrix(draft.vertices, (0, 0, -60), (0, 0, 10), [1.8, 1, .6])
        self.assertIsNone(draft.heat)
        self.assertFalse(draft.computed)
        with self.assertRaisesRegex(ValueError, "Calculate"):
            draft.save(self.root / "stale.npz", *SCENE)
        heat = draft.calculate(1.)
        self.assertIsNot(draft._solver, solver)
        self.assertGreater(np.max(np.abs(heat - original)), .001)
        np.testing.assert_allclose(np.linalg.norm(draft.gradient(), axis=1), 1)
        destination = draft.save(self.root / "nonuniform.npz", *SCENE)
        loaded = FieldDraft.from_field(destination)
        np.testing.assert_allclose(loaded.world_vertices, draft.world_vertices)
        np.testing.assert_allclose(loaded.distance, draft.distance)
        np.testing.assert_array_equal(loaded.heat, heat)

    def test_seed_selection_field_transform_and_reopen_round_trip(self):
        draft = FieldDraft(*grid())
        draft.seeds = set(range(7))
        heat = draft.calculate(2000).copy()
        self.assertAlmostEqual(heat.min(), 0)
        self.assertAlmostEqual(heat.max(), 1)
        self.assertGreater(np.corrcoef(heat, draft.vertices[:, 2])[0, 1], .99)
        solver = draft._solver
        np.testing.assert_allclose(draft.calculate(2000, invert=True), 1 - heat)
        self.assertIs(draft._solver, solver)
        draft.transform = placement_matrix(draft.vertices, (3, 0, 1), (0, 0, 10))
        pose, _, lines = draft.evaluate(*SCENE)
        self.assertGreater(len(lines), 0)
        path = draft.save(self.root / "goal.npz", *SCENE)
        reopened = FieldDraft.from_field(path)
        np.testing.assert_allclose(reopened.world_vertices, draft.world_vertices)
        np.testing.assert_array_equal(reopened.heat, draft.heat)
        self.assertEqual(reopened.seeds, draft.seeds)
        self.assertTrue(reopened.invert)
        from field_scan_loop_simulator_dds_v2 import load_field_state_npz
        loaded = load_field_state_npz(path)
        np.testing.assert_array_equal(loaded.field_vertices_scaled, draft.world_vertices)
        np.testing.assert_array_equal(loaded.heat_norm, draft.heat)
        with np.load(path, allow_pickle=False) as data:
            np.testing.assert_array_equal(data["phi"], pose.phi)
            self.assertTrue(all(data[k].dtype != object for k in data.files))

    def test_resolution_resets_seeds_and_welded_stl_can_be_used(self):
        vertices, faces = grid()
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices * 1000),
                                        o3d.utility.Vector3iVector(faces))
        mesh.compute_vertex_normals()
        source = self.root / "goal.stl"
        self.assertTrue(o3d.io.write_triangle_mesh(str(source), mesh))
        draft = FieldDraft.from_mesh(source)
        self.assertEqual(len(draft.vertices), len(vertices))
        index = int(np.argmin(draft.vertices[:, 2]))
        draft.paint_seed(index, 50, "Add")
        self.assertGreater(len(draft.seeds), 1)
        draft.calculate()
        draft.set_subdivision(1)
        self.assertGreater(len(draft.vertices), len(vertices))
        self.assertFalse(draft.seeds)
        self.assertIsNone(draft.heat)
        with self.assertRaisesRegex(ValueError, "seed"):
            draft.calculate()
        draft.seeds = set(np.flatnonzero(draft.vertices[:, 2] < draft.vertices[:, 2].min() + .001))
        draft.calculate()
        path = draft.save(self.root / "refined.npz", *SCENE)
        reopened = FieldDraft.from_field(path)
        self.assertEqual(reopened.subdivision, 1)
        np.testing.assert_allclose(reopened.vertices, draft.vertices)

    def test_unseeded_components_and_nonintersecting_placement_are_rejected(self):
        vertices, faces = grid()
        draft = FieldDraft(np.vstack((vertices, vertices + (0, .04, 0))), np.vstack((faces, faces + len(vertices))))
        draft.seeds = {0}
        with self.assertRaisesRegex(ValueError, "connected components"):
            draft.calculate()
        draft.seeds.add(len(vertices))
        draft.calculate()
        draft.transform = placement_matrix(draft.vertices, (0, 0, 1000))
        target = self.root / "not_saved.npz"
        with self.assertRaisesRegex(ValueError, "does not intersect"):
            draft.save(target, *SCENE)
        self.assertFalse(target.exists())

    def test_use_saved_field_retains_cycle_and_state_is_editable_after_resume(self):
        inputs = InputOptions()
        options = dict(data_root=ROOT, output_root=self.root / "sessions")
        session = Session(**options, field_path=ROOT / inputs.field_state,
            original_path=ROOT / inputs.original_field_state, scan_path=ROOT / inputs.scan_mesh,
            scan_yaw=inputs.scan_yaw, options=SimulationOptions(voxel_mm=6, checkpoint_every=0))
        parameters = replace(Parameters(), count=2)
        session.accept(session.prepare(parameters).token)
        previous = session.prepare(parameters)
        result, simulation, scan = session.result, session.simulator, session.current_scan
        draft = FieldDraft.from_mesh(ROOT / "mesh/goal_field_original_mm_centered_30.obj")
        draft.seeds = set(np.flatnonzero(draft.vertices[:, 2] < draft.vertices[:, 2].min() + .001))
        draft.calculate()
        source = draft.save(self.root / "new.npz", np.asarray(scan.vertices), np.asarray(scan.triangles))
        session.use_field(source)
        source.unlink()
        self.assertIs(session.result, result)
        self.assertIs(session.simulator, simulation)
        self.assertIs(session.current_scan, scan)
        self.assertEqual(session.revision, 1)
        self.assertIsNone(session.preview)
        with self.assertRaises(ValueError):
            session.accept(previous.token)
        self.assertGreater(session.prepare(parameters).targets.count, 0)
        state = save_state(session, self.root / "edited.b3dstate", parameters, VIEW)
        restored, _, _ = load_state(state, options)
        reopened = FieldDraft.from_field(restored.fixed_field_path)
        self.assertEqual(reopened.seeds, draft.seeds)
        self.assertEqual(restored.revision, 1)
        np.testing.assert_array_equal(restored.result.implicit_field, result.implicit_field)


if __name__ == "__main__":
    unittest.main()
