"""Independent source/endpoint thresholds and migration of saved configurations."""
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
from workbench.config import InputOptions, Parameters, DisplayOptions
from workbench.preferences import options_from_dict
from workbench.session import Session
from workbench.state import save_state, load_state
from workbench.collision_neighbors import ContourNeighbors


class SeparationTests(unittest.TestCase):
    def test_old_settings_initialize_both_controls_and_new_values_win(self):
        legacy = options_from_dict(Parameters, dict(separation_mm=35))
        self.assertEqual(legacy.source_separation_mm, 35)
        self.assertEqual(legacy.endpoint_separation_mm, 35)
        mixed = options_from_dict(Parameters, dict(separation_mm=35, endpoint_separation_mm=20))
        self.assertEqual(mixed.source_separation_mm, 35)
        self.assertEqual(mixed.endpoint_separation_mm, 20)
        new = options_from_dict(Parameters, dict(source_separation_mm=30, endpoint_separation_mm=25))
        self.assertEqual((new.source_separation_mm, new.endpoint_separation_mm), (30, 25))
        for key in ("source_separation_mm", "endpoint_separation_mm"):
            with self.assertRaises(ValueError):
                options_from_dict(Parameters, {key: -1})

    def test_neighbor_source_spacing_uses_only_source_control(self):
        graph = ContourNeighbors(np.array([[0., 0, 0], [.03, 0, 0]]), [[0, 1]], .003)
        source = np.array([.012, 0, 0])
        other = np.array([.006, 0, 0])
        p = Parameters(source_separation_mm=10, endpoint_separation_mm=0)
        self.assertFalse(graph.separated(graph.node(source), source, .04, [other], [.04], p))
        p = replace(p, source_separation_mm=0, endpoint_separation_mm=100)
        self.assertTrue(graph.separated(graph.node(source), source, .04, [other], [.04], p))

    def test_endpoint_edit_keeps_sources_and_field_fixed_and_state_retains_both(self):
        inputs = InputOptions()
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache") as folder:
            kwargs = dict(data_root=ROOT, output_root=Path(folder), field_path=ROOT / inputs.field_state,
                original_path=ROOT / inputs.original_field_state, scan_path=ROOT / inputs.scan_mesh,
                scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw)
            s = Session(**kwargs)
            p = Parameters(mode="contour_heat_lift", count=8, source_separation_mm=35,
                endpoint_separation_mm=10, orientation_auto_update=False, clamp_to_cone=True, cone_deg=30)
            loose = s.prepare(p)
            strict = s.prepare(replace(p, endpoint_separation_mm=50))
            np.testing.assert_array_equal(loose.candidates.source_points, strict.candidates.source_points)
            np.testing.assert_array_equal(loose.candidates.points, strict.candidates.points)
            self.assertIs(loose.orientation_field, strict.orientation_field)
            self.assertGreater(loose.targets.count, strict.targets.count)
            self.assertEqual(strict.input_metadata["batch_accounting"]["selected_sources"], 8)
            reselection = s.prepare(replace(p, source_separation_mm=30))
            self.assertFalse(np.array_equal(loose.candidates.source_points, reselection.candidates.source_points))
            view = dict(display=DisplayOptions().__dict__, camera=dict(position=[1, 1, 1], focal_point=[0, 0, 0], up=[0, 0, 1],
                parallel_scale=1, parallel_projection=True, view_angle=30))
            destination = Path(folder) / "separation.b3dstate"
            save_state(s, destination, p, view)
            restored, restored_p, _ = load_state(destination, kwargs)
            self.assertEqual(restored_p.source_separation_mm, 35)
            self.assertEqual(restored_p.endpoint_separation_mm, 10)
            reopened = restored.prepare(restored_p)
            np.testing.assert_array_equal(reopened.candidates.source_points, loose.candidates.source_points)
            np.testing.assert_array_equal(reopened.targets.end_points, loose.targets.end_points)


if __name__ == "__main__":
    unittest.main()
