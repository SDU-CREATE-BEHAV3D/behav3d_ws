"""Ordered contour retries, branch isolation, spacing and simulator adapters."""
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.config import InputOptions, Parameters
from workbench.session import Session
from workbench.collision import filter_targets
from workbench.collision_neighbors import ContourNeighbors, recover_neighbors
from lib_scalar.print_targets import OrientedLineTargets


def line():
    points = np.array([[0., 0, 0], [.018, 0, 0]])
    return ContourNeighbors(points, np.array([[0, 1]]), .003)


def target(sources, endpoint_x=None):
    sources = np.asarray(sources).reshape(-1, 3)
    ends = sources + [0, 0, .02]
    if endpoint_x is not None:
        ends[:, 0] = endpoint_x
    axes = np.tile([0., 0, 1], (len(sources), 1))
    return OrientedLineTargets(sources.copy(), ends, axes.copy(), axes.copy())


class Checker:
    def __init__(self, blocked):
        self.blocked, self.pose_checks = blocked, 0
    def endpoint_collides(self, targets, parameters):
        self.pose_checks += 1
        return self.blocked(targets.end_points[0])


class NeighborTests(unittest.TestCase):
    def test_two_each_side_order_and_larger_count(self):
        graph = line()
        source = np.array([.009, 0, 0])
        neighbors = list(graph.neighbors(source, 2))
        self.assertEqual([x[0] for x in neighbors], [-1, 1, -2, 2])
        np.testing.assert_allclose([x[2][0] for x in neighbors], [.006, .012, .003, .015])
        self.assertEqual(len(list(graph.neighbors(source, 5))), 6)
        self.assertEqual(len(list(graph.neighbors(np.zeros(3), 2))), 2)

    def test_no_jump_to_nearby_branch_or_through_junction(self):
        points = np.array([[0., 0, 0], [.018, 0, 0], [0, .001, 0], [.018, .001, 0]])
        graph = ContourNeighbors(points, [[0, 1], [2, 3]], .003)
        self.assertTrue(all(item[2][1] == 0 for item in graph.neighbors([.009, 0, 0], 10)))
        junction = ContourNeighbors(np.array([[0., 0, 0], [.009, 0, 0], [-.009, 0, 0], [0, .009, 0]]),
                                   [[0, 1], [0, 2], [0, 3]], .003)
        self.assertEqual(list(junction.neighbors(np.zeros(3), 2)), [])

    def test_closed_loop_wraps_without_duplicate_or_original(self):
        points = np.array([[0., 0, 0], [.003, 0, 0], [.003, .003, 0], [0, .003, 0]])
        graph = ContourNeighbors(points, [[0, 1], [1, 2], [2, 3], [3, 0]], .003)
        neighbors = list(graph.neighbors(points[0], 10))
        self.assertEqual(len(neighbors), 3)
        self.assertEqual(len({x[1] for x in neighbors}), 3)
        self.assertTrue(all(np.linalg.norm(x[2]) > 1e-10 for x in neighbors))

    def test_source_spacing_fixed_and_width_dependent(self):
        graph = line()
        source = np.array([.009, 0, 0])
        node = graph.node(source)
        self.assertFalse(graph.separated(node, source, .01, [np.array([.006, 0, 0])], [.01], Parameters(source_separation_mm=4)))
        self.assertFalse(graph.separated(node, source, .01, [source], [.01], Parameters(source_separation_mm=0)))
        p = Parameters(width_mode="field", overlap_mm=2)
        self.assertTrue(graph.separated(node, source, .004, [np.array([.003, 0, 0])], [.004], p))
        self.assertFalse(graph.separated(node, source, .02, [np.array([.003, 0, 0])], [.02], p))

    def test_blocked_original_recovers_neighbor_and_updates_width_and_trace(self):
        sources = np.array([[.009, 0, 0]])
        nominal = target(sources)
        p = Parameters(collision_max_angle_deg=0, collision_retry_neighbors=True, collision_neighbors_per_side=2)
        checker = Checker(lambda end: abs(end[0] - .009) < 1e-8)
        batch = filter_targets(nominal, sources, checker, None, p)
        result = recover_neighbors(batch, nominal, sources, [.042], line(),
            lambda source: (target(source), .03), checker, None, p)
        self.assertEqual(result.statistics["neighbor_recovered"], 1)
        self.assertEqual(result.statistics["rejected"], 0)
        np.testing.assert_allclose(result.sources[0], [.006, 0, 0])
        self.assertEqual(result.bead_widths[0], .03)
        self.assertEqual(result.statistics["candidates"][0]["attempts"][-1]["neighbor_step"], -1)
        self.assertEqual(result.statistics["candidates"][0]["neighbor_step"], -1)

    def test_respects_endpoint_spacing_and_exhaustion_limit(self):
        p = Parameters(collision_max_angle_deg=0, collision_neighbors_per_side=2, source_separation_mm=4, endpoint_separation_mm=4)
        sources = np.array([[0., 0, 0], [.009, 0, 0]])
        nominal = target(sources)
        checker = Checker(lambda end: end[0] > .001)
        batch = filter_targets(nominal, sources, checker, None, p)
        result = recover_neighbors(batch, nominal, sources, [.042, .042], line(),
            lambda source: (target(source, endpoint_x=0.), .042), checker, None, p)
        self.assertEqual(result.targets.count, 1)
        attempts = result.statistics["candidates"][1]["attempts"]
        self.assertTrue(any(x["reason"] == "Neighbor endpoint spacing" for x in attempts))
        checker = Checker(lambda end: True)
        batch = filter_targets(target(sources[1:]), sources[1:], checker, None, p)
        result = recover_neighbors(batch, target(sources[1:]), sources[1:], [.042], line(),
            lambda source: (target(source), .042), checker, None, p)
        self.assertEqual(result.targets.count, 0)
        self.assertEqual(result.statistics["neighbor_sources_tried"], 4)
        self.assertEqual(checker.pose_checks, 5)

    def test_session_neighbor_adapter_all_modes_and_width_field(self):
        inputs = InputOptions()
        xacro = ROOT.parent / "j1_build_publish/src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro"
        if not xacro.is_file():
            from workbench.tool_geometry import resolve_xacro
            xacro = resolve_xacro(ROOT)
        class FakeChecker:
            def __init__(self, tool, vertices, faces):
                self.tool, self.pose_checks = tool, 0
            def endpoint_collides(self, targets, parameters):
                self.pose_checks += 1
                return np.linalg.norm(targets.end_points[0] - blocked) < 1e-8
        modes = ["z_lift", "gradient_lift", "gradient_walk", "contour_tangent_lift", "contour_heat_lift"]
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache") as folder:
            for mode in modes + ["width_field"]:
                with self.subTest(mode=mode):
                    s = Session(data_root=ROOT, output_root=Path(folder), field_path=ROOT / inputs.field_state,
                        original_path=ROOT / inputs.original_field_state, scan_path=ROOT / inputs.scan_mesh,
                        scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw)
                    p = Parameters(mode=mode if mode != "width_field" else "contour_heat_lift", count=1,
                        clamp_to_cone=True, cone_deg=25, collision_max_angle_deg=0, collision_xacro_path=str(xacro),
                        collision_retry_neighbors=True)
                    if mode == "width_field":
                        p = replace(p, width_mode="field", width_field_path=str(ROOT / "mesh/fields/width_field_inverse_heat_centered_30.npz"))
                    baseline = s.prepare(p)
                    self.assertEqual(baseline.targets.count, 1)
                    blocked = baseline.targets.end_points[0].copy()
                    with patch("lib_scalar.collision.MeshChecker", FakeChecker):
                        preview = s.prepare(replace(p, collision_enabled=True))
                    self.assertEqual(preview.targets.count, 1)
                    self.assertEqual(preview.rules["collision"]["neighbor_recovered"], 1)
                    self.assertGreater(np.linalg.norm(preview.sources[0] - baseline.sources[0]), 1e-5)
                    self.assertEqual(preview.bead_widths_m.shape, (1,))
                    self.assertTrue(np.isfinite(preview.bead_widths_m).all())
                    if mode in {"contour_tangent_lift", "contour_heat_lift", "width_field"}:
                        np.testing.assert_allclose(preview.targets.end_points,
                            preview.sources + p.height_mm * .001 * preview.targets.end_z_dirs, atol=1e-8)
                    if mode in {"contour_heat_lift", "width_field"}:
                        self.assertIs(preview.orientation_field, baseline.orientation_field)


if __name__ == "__main__":
    unittest.main()
