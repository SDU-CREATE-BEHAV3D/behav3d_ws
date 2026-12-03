"""Balanced batch-loss accounting and unchanged source selection with counters."""
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.config import Parameters, InputOptions
from workbench.batch_diagnostics import batch_accounting, shortfall_message
from workbench.session import Session
from lib_scalar.generate_print_points import generate_print_points


class BatchDiagnosticsTests(unittest.TestCase):
    def test_full_batch_is_silent_and_short_batch_has_only_nonzero_reasons(self):
        generation = dict(eligible_sources=340, selected_sources=8, generated=8, walk_rejected=0)
        self.assertIsNone(shortfall_message(batch_accounting(Parameters(count=8), generation, {}, 8)))
        info = batch_accounting(Parameters(count=8), generation, dict(endpoint_spacing_removed=2), 6)
        self.assertEqual(len(info["reasons"]), 1)
        self.assertEqual(info["reasons"][0]["count"], 2)
        self.assertIn("3D endpoint spacing", shortfall_message(info))
        self.assertIn("requested 8 → generated 8 → accepted 6", shortfall_message(info))
        self.assertNotIn("collision", shortfall_message(info))

    def test_every_stage_adds_up_without_counting_recovered_neighbors_as_losses(self):
        # 12 requested, 10 eligible, 8 source-spaced, 7 walked, 6 post-rules,
        # 5 collision survivors (including neighbor recovery), 4 after final spacing.
        generation = dict(eligible_sources=10, selected_sources=8, generated=7, walk_rejected=1)
        rules = dict(endpoint_spacing_removed=1, collision=dict(rejected=1, neighbor_recovered=2,
                     endpoint_spacing_removed_after_search=1))
        info = batch_accounting(Parameters(count=12, mode="gradient_walk"), generation, rules, 4)
        self.assertEqual(sum(r["count"] for r in info["reasons"]), info["unfilled"])
        self.assertEqual(info["unfilled"], 8)
        self.assertTrue(any("final phi below" in r["reason"] for r in info["reasons"]))

    def test_counters_do_not_change_selection_or_arrays(self):
        points = np.array([[x, 0., 0.] for x in np.linspace(0, .1, 21)])
        lines = np.array([[i, i + 1] for i in range(len(points) - 1)])
        args = dict(polyline_points=points, polyline_lines=lines, field_vertices_world=points,
                    field_scalar=points[:, 0], count=8, min_spacing=.035, candidate_mode="z_lift", lift_height=.02)
        ordinary = generate_print_points(**args)
        diagnostic = {}
        counted = generate_print_points(**args, diagnostics=diagnostic)
        for name in ("points", "source_points", "scalar_values", "polyline_indices", "segment_start_points"):
            np.testing.assert_array_equal(getattr(ordinary, name), getattr(counted, name))
        self.assertEqual(diagnostic["eligible_sources"], len(points))
        self.assertEqual(diagnostic["selected_sources"], len(counted.points))
        self.assertLess(diagnostic["selected_sources"], 8)
        info = batch_accounting(Parameters(count=8, source_separation_mm=35, endpoint_separation_mm=35), diagnostic, {}, len(counted.points))
        self.assertEqual(info["unfilled"], sum(x["count"] for x in info["reasons"]))
        self.assertIn("contour source separation (35 mm)", shortfall_message(info))

    def test_empty_contour_and_width_spacing(self):
        diagnostics = {}
        generate_print_points(polyline_points=np.empty((0, 3)), polyline_lines=np.empty((0, 2), int),
            field_vertices_world=np.empty((0, 3)), field_scalar=np.empty(0), count=8, diagnostics=diagnostics)
        info = batch_accounting(Parameters(count=8), diagnostics, {}, 0)
        self.assertEqual(info["reasons"], [dict(count=8, reason="insufficient eligible contour samples")])
        info = batch_accounting(Parameters(count=8, width_mode="field", overlap_mm=4),
            dict(eligible_sources=340, selected_sources=6, generated=6, walk_rejected=0), {}, 6)
        self.assertIn("width-field source spacing", shortfall_message(info))

    def test_actual_session_sums_and_records_only_shortfall_in_telemetry(self):
        import json
        inputs = InputOptions()
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache") as folder:
            session = Session(data_root=ROOT, output_root=Path(folder), field_path=ROOT / inputs.field_state,
                original_path=ROOT / inputs.original_field_state, scan_path=ROOT / inputs.scan_mesh,
                scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw)
            for mode in ("gradient_lift", "gradient_walk", "contour_tangent_lift", "contour_heat_lift", "z_lift"):
                preview = session.prepare(Parameters(mode=mode, count=8, clamp_to_cone=True, cone_deg=25))
                info = preview.rules["batch_accounting"]
                self.assertEqual(info["requested"], 8)
                self.assertEqual(info["accepted"], preview.targets.count)
                self.assertEqual(sum(r["count"] for r in info["reasons"]), info["unfilled"])
                self.assertIs(info, preview.input_metadata["batch_accounting"])
            complete = session.prepare(Parameters(count=1))
            self.assertEqual(complete.targets.count, 1)
            records = [json.loads(line) for line in (session.output / "performance.jsonl").read_text().splitlines()]
            finishes = [r for r in records if r["operation"] == "candidates" and r["state"] == "finished"]
            self.assertNotIn("shortfall", finishes[-1])
            self.assertTrue(any("shortfall" in r for r in finishes[:-1]))


if __name__ == "__main__":
    unittest.main()
