"""Contour geometry, outward signs, branch isolation and source-based lifts."""
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.contour_orientation import ContourOrientation
from workbench.preferences import options_from_dict
from workbench.session import Session
from lib_scalar.extract_phi_contour import extract_phi_contour
from lib_scalar.print_targets import OrientedLineTargets


def plane():
    n = 41
    v = np.array([(x, 0, z) for z in np.linspace(0, .2, n) for x in np.linspace(-.1, .1, n)])
    f = []
    for i in range(n - 1):
        for j in range(n - 1):
            a = i * n + j
            f.extend(((a, a + 1, a + n), (a + 1, a + n + 1, a + n)))
    return v, np.array(f)


class ContourOrientationTests(unittest.TestCase):
    def test_exact_contour_and_sign_ignore_segment_order_and_face_winding(self):
        v, f = plane()
        phi = v[:, 2] - .043
        points, lines = extract_phi_contour(v, f, phi)
        for faces, segments in ((f, lines), (f[:, ::-1], lines[::-1, ::-1])):
            sampler = ContourOrientation(v, faces)
            directions = sampler.solve(points, segments, phi, 3, 40)
            self.assertTrue(directions.valid.all())
            np.testing.assert_allclose(directions.points[:, 2], .043, atol=1e-12)
            np.testing.assert_allclose(directions.vectors, np.tile([0, 0, 1], (len(directions.points), 1)), atol=1e-10)
            np.testing.assert_allclose(np.sum(directions.vectors * directions.tangents, axis=1), 0, atol=1e-12)

    def test_arc_window_reduces_local_peak_and_preserves_outward_side(self):
        v, f = plane()
        phi = v[:, 2] - (.06 + .025 * np.exp(-(v[:, 0] / .01) ** 2))
        points, lines = extract_phi_contour(v, f, phi)
        sampler = ContourOrientation(v, f)
        raw = sampler.solve(points, lines, phi, 3, 0)
        smooth = sampler.solve(points, lines, phi, 3, 80)
        np.testing.assert_array_equal(raw.points, smooth.points)
        central = np.abs(raw.points[:, 0]) < .02
        self.assertGreater(np.mean(smooth.vectors[central, 2]), np.mean(raw.vectors[central, 2]) + .1)
        normals, outward = sampler.surface_frame(smooth.points, smooth.phi_gradients)
        self.assertGreaterEqual(np.min(np.sum(smooth.vectors * outward, axis=1)), -1e-10)
        np.testing.assert_allclose(np.linalg.norm(smooth.vectors, axis=1), 1)
        np.testing.assert_allclose(np.sum(smooth.vectors * normals, axis=1), 0, atol=1e-10)

    def test_nearby_branches_do_not_mix_and_targets_use_original_source(self):
        v, f = plane()
        count = len(v)
        v = np.vstack((v, v + [0, .001, 0]))
        f = np.vstack((f, f + count))
        phi = np.r_[v[:count, 2] - .043, .045 - v[count:, 2]]
        points, lines = extract_phi_contour(v, f, phi)
        sampler = ContourOrientation(v, f)
        directions = sampler.solve(points, lines, phi, 3, 100)
        front = directions.points[:, 1] < .0005
        np.testing.assert_allclose(directions.vectors[front, 2], 1)
        np.testing.assert_allclose(directions.vectors[~front, 2], -1)
        self.assertEqual(len(directions.curves), 2)
        sources = np.array([[0, 0, .043], [0, .001, .045]])
        endpoints = np.array([[0, .001, .06], [0, 0, .06]])
        targets = OrientedLineTargets(sources.copy(), endpoints.copy(), np.tile([0., 0, 1], (2, 1)), np.tile([0., 0, 1], (2, 1)))
        oriented = sampler.orient(targets, directions, sources)
        np.testing.assert_allclose(oriented.end_z_dirs[:, 2], [1, -1])
        np.testing.assert_array_equal(oriented.end_points, endpoints)

    def test_sharp_peak_at_mesh_vertices_does_not_reverse_the_local_axis(self):
        v, f = plane()
        phi = v[:, 2] - (.04 + np.maximum(0, .04 - 4 * np.abs(v[:, 0])))
        points, lines = extract_phi_contour(v, f, phi)
        sampler = ContourOrientation(v, f)
        for window in (0, 40, 100):
            directions = sampler.solve(points, lines, phi, 5, window)
            self.assertTrue(directions.valid.all())
            self.assertGreater(np.min(directions.vectors[:, 2]), 0)

    def test_closed_contour_wrap_and_empty_contour(self):
        v, f = plane()
        angle = np.linspace(0, 2 * np.pi, 81)[:-1]
        points = np.c_[.03 * np.cos(angle), np.zeros(len(angle)), .1 + .03 * np.sin(angle)]
        lines = np.c_[np.arange(len(angle)), np.roll(np.arange(len(angle)), -1)]
        phi = v[:, 0] ** 2 + (v[:, 2] - .1) ** 2 - .03 ** 2
        sampler = ContourOrientation(v, f)
        directions = sampler.solve(points, lines, phi, 3, 500)
        radial = directions.points - [0, 0, .1]
        radial /= np.linalg.norm(radial, axis=1)[:, None]
        self.assertGreater(np.min(np.sum(directions.vectors * radial, axis=1)), .98)
        self.assertEqual(len(directions.curves), 1)
        self.assertTrue(directions.curves[0].closed)
        empty = sampler.solve(np.empty((0, 3)), np.empty((0, 2), int), phi, 3, 40)
        self.assertEqual(len(empty.points), 0)
        self.assertEqual(len(empty.curves), 0)

    def test_base_direction_controls_displacement_including_cone(self):
        v, f = plane()
        phi = v[:, 2] - .07 - .5 * v[:, 0]
        points, lines = extract_phi_contour(v, f, phi)
        sampler = ContourOrientation(v, f)
        directions = sampler.solve(points, lines, phi, 3, 40)
        source = np.array([[0., 0, .07]])
        legacy = OrientedLineTargets(source, source + [0, 0, .02], np.array([[0., 0, 1]]), np.array([[0., 0, 1]]))
        lifted = sampler.lift(legacy, directions, source, .02)
        expected = np.array([[-.5, 0, 1]]) / np.sqrt(1.25)
        np.testing.assert_allclose(lifted.end_z_dirs, expected, atol=1e-8)
        np.testing.assert_allclose(lifted.end_points, source + .02 * expected, atol=1e-10)
        self.assertLess(lifted.end_points[0, 0], 0)
        clamped = sampler.lift(legacy, directions, source, .02, clamp=True, cone_deg=5)
        np.testing.assert_allclose(clamped.end_points - source, .02 * clamped.end_z_dirs)
        self.assertAlmostEqual(np.linalg.norm(clamped.end_points - source), .02)
        self.assertLessEqual(np.degrees(np.arccos(clamped.end_z_dirs[0, 2])), 5.00001)

    def test_heat_preferences_keep_separate_comparison_mode(self):
        migrated = options_from_dict(Parameters, dict(mode="contour_heat_lift", orientation_heat_t=2000,
                                    orientation_smoothing=8, orientation_lookahead_mm=20))
        self.assertEqual(migrated.mode, "contour_heat_lift")
        self.assertFalse(hasattr(migrated, "orientation_lookahead_mm"))
        self.assertTrue(migrated.orientation_field_displacement)
        self.assertFalse(migrated.orientation_auto_update)
        self.assertFalse(DisplayOptions().layers["orientation_field_seeds"])
        self.assertEqual(migrated.orientation_window_mm, 40)
        display = options_from_dict(DisplayOptions, dict(layers=dict(orientation_heat=True, orientation_seeds=False)))
        self.assertTrue(display.layers["orientation_heat"])
        self.assertFalse(display.layers["orientation_field_seeds"])
        with self.assertRaises(ValueError):
            replace(migrated, orientation_window_mm=-1).validate()

    def test_restored_heat_smoothing_keeps_scalar_and_handles_missing_seeds(self):
        from workbench.heat_orientation import HeatOrientation
        v, f = plane()
        phi = v[:, 2] - (.06 + .015 * np.sin(v[:, 0] * 100))
        sampler = HeatOrientation(v, f, 1.)
        raw = sampler.solve(phi, 0)
        smooth = sampler.solve(phi, 12)
        np.testing.assert_array_equal(raw.seeds, np.flatnonzero(phi <= 0))
        np.testing.assert_array_equal(raw.heat, smooth.heat)
        a, b = sampler.edges.T
        keep = smooth.active[a] & smooth.active[b]
        energy = lambda vectors: np.mean(np.sum((vectors[a[keep]] - vectors[b[keep]]) ** 2, axis=1))
        self.assertLess(energy(smooth.vectors), energy(raw.vectors))
        self.assertTrue(np.isfinite(smooth.vectors).all())
        np.testing.assert_allclose(np.linalg.norm(smooth.vectors[smooth.active], axis=1), 1)
        empty = sampler.solve(np.ones(len(v)), 8)
        self.assertFalse(empty.active.any())

    def test_occupied_heat_seeds_exclude_unknown_scan_and_unoccupied_components(self):
        from workbench.heat_orientation import HeatOrientation
        v, f = plane()
        n = len(v)
        v = np.vstack((v, v + [0, .01, 0]))
        f = np.vstack((f, f + n))
        phi = np.r_[v[:n, 2] - .043, np.ones(n)]
        phi[0], phi[1], phi[2] = np.nan, -np.inf, np.inf
        phi[3] = 0
        sampler = HeatOrientation(v, f, 1.)
        field = sampler.solve(phi, 8)
        np.testing.assert_array_equal(field.seeds, np.flatnonzero(np.isfinite(phi) & (phi <= 0)))
        self.assertIn(3, field.seeds)
        self.assertTrue(np.isnan(field.heat[n:]).all())
        self.assertFalse(field.active[n:].any())
        occupied = sampler.solve(-np.ones(len(v)), 8)
        np.testing.assert_array_equal(occupied.seeds, np.arange(len(v)))
        self.assertFalse(occupied.active.any())
        np.testing.assert_array_equal(occupied.vectors, np.zeros_like(v))

    def test_signed_initial_temperatures_diffuse_without_overwriting_seeds(self):
        from workbench.heat_orientation import HeatOrientation
        v, f = plane()
        sampler = HeatOrientation(v, f, 1.)
        phi = v[:, 2] - .043
        phi[sampler.boundary_vertices[-1]] = np.nan
        baseline = sampler.solve(phi, 8)
        disabled = sampler.solve(phi, 8, boundary_seeds=False, boundary_seed_value=-9.)
        np.testing.assert_array_equal(disabled.heat, baseline.heat)
        np.testing.assert_array_equal(disabled.vectors, baseline.vectors)
        extra = sampler.boundary_vertices[np.isfinite(phi[sampler.boundary_vertices]) & (phi[sampler.boundary_vertices] > 0)]
        occupied = np.flatnonzero(np.isfinite(phi) & (phi <= 0))
        field = sampler.solve(phi, 8, boundary_seeds=True, boundary_seed_value=-1.)
        np.testing.assert_array_equal(field.seeds, np.union1d(occupied, extra))
        self.assertGreater(np.min(field.heat), -1.)
        self.assertLess(np.max(field.heat), 1.)
        self.assertLess(np.mean(field.heat[extra]), 0.)
        self.assertGreater(np.mean(field.heat[occupied]), 0.)
        self.assertTrue(np.isfinite(field.vectors).all())
        interior = np.setdiff1d(np.arange(len(v)), field.seeds)
        self.assertGreater(np.max(np.abs(field.heat[interior] - baseline.heat[interior])), .01)
        without_occupied = sampler.solve(np.ones(len(v)), 0, boundary_seeds=True)
        np.testing.assert_array_equal(without_occupied.seeds, sampler.boundary_vertices)
        self.assertTrue(without_occupied.active.all())
        self.assertTrue(np.all(without_occupied.heat < 0))
        self.assertTrue(np.all(without_occupied.heat > -1))
        with self.assertRaises(ValueError):
            sampler.solve(phi, 8, boundary_seeds=True, boundary_seed_value=float('nan'))

    def test_zero_initial_boundary_matches_baseline_and_diffusion_is_linear(self):
        from workbench.heat_orientation import HeatOrientation
        v, f = plane()
        phi = v[:, 2] - .043
        sampler = HeatOrientation(v, f, 4.)
        baseline = sampler.solve(phi, 0)
        zero = sampler.solve(phi, 0, boundary_seeds=True, boundary_seed_value=0.)
        minus_one = sampler.solve(phi, 0, boundary_seeds=True, boundary_seed_value=-1.)
        minus_two = sampler.solve(phi, 0, boundary_seeds=True, boundary_seed_value=-2.)
        np.testing.assert_array_equal(zero.heat, baseline.heat)
        np.testing.assert_allclose(minus_two.heat, 2 * minus_one.heat - zero.heat, atol=1e-12)
        occupied = sampler.solve(-np.ones(len(v)), 0, boundary_seeds=True)
        np.testing.assert_array_equal(occupied.heat, np.ones(len(v)))
        np.testing.assert_array_equal(occupied.vectors, np.zeros_like(v))

    def test_heat_flow_points_away_from_hot_occupied_vertices_and_time_spreads_heat(self):
        from workbench.heat_orientation import HeatOrientation
        v, f = plane()
        phi = v[:, 2] - .043
        field = HeatOrientation(v, f, 1.).solve(phi, 0)
        center = (np.abs(v[:, 0]) < .02) & (v[:, 2] > .05) & (v[:, 2] < .1)
        self.assertGreater(np.mean(field.raw[center, 2]), .99)
        self.assertLess(np.mean(field.heat[v[:, 2] > .15]), np.mean(field.heat[center]))
        longer = HeatOrientation(v, f, 50.).solve(phi, 0)
        self.assertLess(np.std(longer.heat), np.std(field.heat))
        self.assertGreater(np.mean(longer.heat[v[:, 2] > .15]), np.mean(field.heat[v[:, 2] > .15]))

    def test_mode_lifts_from_selected_sources_and_updates_with_each_contour(self):
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache/tmp") as directory:
            inp = InputOptions()
            session = Session(ROOT, Path(directory), field_path=ROOT / inp.field_state,
                original_path=ROOT / inp.original_field_state, scan_path=ROOT / inp.scan_mesh,
                scan_yaw=inp.scan_yaw, options=SimulationOptions(voxel_mm=6, checkpoint_every=0))
            baseline_parameters = replace(Parameters(), count=3, clamp_to_cone=False)
            baseline = session.prepare(baseline_parameters)
            original_heat = session.field.heat_norm.copy()
            p = replace(baseline_parameters, mode="contour_tangent_lift")
            preview = session.prepare(p, include_phantom=True)
            np.testing.assert_array_equal(preview.targets.start_points, baseline.targets.start_points)
            np.testing.assert_allclose(preview.targets.end_points,
                preview.sources + p.height_mm * .001 * preview.targets.end_z_dirs)
            np.testing.assert_array_equal(preview.candidates.sampling_points, baseline.candidates.sampling_points)
            np.testing.assert_array_equal(original_heat, session.field.heat_norm)
            np.testing.assert_allclose(np.linalg.norm(preview.targets.end_z_dirs, axis=1), 1)
            self.assertGreater(len(preview.contour_orientation.points), 0)
            self.assertFalse(preview.phantom_surface.is_empty)
            self.assertEqual(preview.input_metadata["orientation"]["averaging_window_mm"], p.orientation_window_mm)
            sampler = session.orientation_solver
            old_points = preview.contour_orientation.points.copy()
            session.accept(preview.token)
            following = session.prepare(p)
            self.assertIs(session.orientation_solver, sampler)
            self.assertGreater(following.targets.count, 0)
            self.assertFalse(np.array_equal(old_points, following.contour_orientation.points))
            self.assertIsNone(session.prepare(baseline_parameters).contour_orientation)
            legacy = session.preview
            hp = replace(baseline_parameters, mode="contour_heat_lift", orientation_field_displacement=False)
            heat = session.prepare(hp)
            np.testing.assert_array_equal(heat.targets.end_points, legacy.targets.end_points)
            np.testing.assert_array_equal(heat.targets.start_points, legacy.targets.start_points)
            np.testing.assert_array_equal(session.field.heat_norm, original_heat)
            self.assertIsNone(heat.contour_orientation)
            self.assertGreater(len(heat.orientation_field.seeds), 0)
            np.testing.assert_array_equal(heat.orientation_field.seeds,
                np.flatnonzero(np.isfinite(heat.pose.phi) & (heat.pose.phi <= 0)))
            self.assertEqual(heat.input_metadata["orientation"]["seed_source"], "occupied_vertices")
            self.assertEqual(heat.input_metadata["orientation"]["calculation"], "vector_heat_initial_temperature_v1")
            self.assertEqual(heat.input_metadata["orientation"]["initial_occupied_temperature"], 1.)
            self.assertEqual(heat.input_metadata["orientation"]["initial_other_temperature"], 0.)
            self.assertEqual(heat.input_metadata["orientation"]["vector_direction"], "negative_temperature_gradient")
            self.assertEqual(heat.input_metadata["orientation"]["application"], "final_axes_only")
            heat_solver = session.heat_orientation_solver
            lifted = session.prepare(replace(hp, orientation_field_displacement=True))
            self.assertIs(session.heat_orientation_solver, heat_solver)
            np.testing.assert_allclose(lifted.targets.end_points,
                lifted.sources + hp.height_mm * .001 * lifted.targets.end_z_dirs)
            held = lifted.orientation_field
            old_version = lifted.input_metadata["orientation"]["field_version"]
            changed = replace(hp, orientation_smoothing=15, orientation_field_displacement=True)
            pending = session.prepare(changed)
            self.assertIs(pending.orientation_field, held)
            self.assertEqual(pending.input_metadata["orientation"]["smoothing_iterations"], hp.orientation_smoothing)
            session.accept(pending.token)
            following = session.prepare(changed)
            self.assertIs(following.orientation_field, held)
            refreshed = session.prepare(changed, refresh_orientation=True)
            self.assertIsNot(refreshed.orientation_field, held)
            self.assertNotEqual(refreshed.input_metadata["orientation"]["field_version"], old_version)
            self.assertEqual(refreshed.input_metadata["orientation"]["updated_at_cycle"], session.revision)
            self.assertEqual(refreshed.input_metadata["orientation"]["smoothing_iterations"], 15)
            automatic = replace(changed, orientation_auto_update=True)
            same_cycle = session.prepare(automatic)
            self.assertIs(same_cycle.orientation_field, refreshed.orientation_field)
            session.accept(same_cycle.token)
            next_cycle = session.prepare(automatic)
            self.assertIsNot(next_cycle.orientation_field, refreshed.orientation_field)
            self.assertEqual(next_cycle.input_metadata["orientation"]["updated_at_cycle"], session.revision)
            np.testing.assert_array_equal(next_cycle.orientation_field.seeds,
                np.flatnonzero(np.isfinite(next_cycle.pose.phi) & (next_cycle.pose.phi <= 0)))
            self.assertIs(session.prepare(automatic).orientation_field, next_cycle.orientation_field)
            manual = session.prepare(changed)
            session.accept(manual.token)
            self.assertIs(session.prepare(changed).orientation_field, next_cycle.orientation_field)
            self.assertIsNone(session.prepare(p).orientation_field)


if __name__ == "__main__":
    unittest.main()
