"""Visual history uses saved targets, never DDS replay or surface extraction."""
from dataclasses import asdict, replace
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
from workbench.config import InputOptions, Parameters, SimulationOptions, DisplayOptions
from workbench.session import Session
from workbench.state import save_state, load_state
from workbench.target_timeline import historical_scene, bead_vertices


class TargetTimelineTests(unittest.TestCase):
    def test_nominal_profile_uses_top_reference(self):
        points = bead_vertices(.04, .02)
        self.assertAlmostEqual(points[:, 2].max(), 0)
        self.assertAlmostEqual(points[:, 2].min(), -.02)
        self.assertAlmostEqual(points[:, 0].max(), .02)

    def test_reconstruct_and_resume_use_only_recorded_targets_and_inputs(self):
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache/tmp") as directory:
            inputs = InputOptions()
            location = dict(data_root=ROOT, output_root=Path(directory))
            session = Session(**location, field_path=ROOT / inputs.field_state,
                original_path=ROOT / inputs.original_field_state, scan_path=ROOT / inputs.scan_mesh,
                scan_yaw=inputs.scan_yaw, options=SimulationOptions(voxel_mm=6, checkpoint_every=0))
            p = replace(Parameters(), count=2)
            session.accept(session.prepare(p).token)
            p2 = replace(p, width_mm=30, height_mm=12, deposit_mode="dot")
            session.accept(session.prepare(p2).token)
            result = session.result
            data = dict(history=session.history, output=session.output, session_inputs=dict(
                scan_mesh=str(session.scan_path), scan_scale=session.scan_scale, scan_yaw=session.scan_yaw))
            files = sorted(path.relative_to(session.output).as_posix() for path in session.output.rglob("*") if path.is_file())
            with patch("dds.Simulator", side_effect=AssertionError("No DDS construction")), \
                 patch.object(type(result.analysis), "surface_mesh", side_effect=AssertionError("No isosurface extraction")):
                _, empty, points, _ = historical_scene(data, 0)
                self.assertEqual(empty.n_points, 0)
                self.assertEqual(len(points), 0)
                _, first, points, _ = historical_scene(data, 1)
                self.assertGreater(first.n_cells, 0)
                self.assertEqual(len(points), 2 * session.history[0]["targets"])
                _, second, points, _ = historical_scene(data, 2)
                self.assertGreater(second.n_cells, first.n_cells)
                self.assertEqual(len(points), 2 * session.target_history.count)
            self.assertIs(session.result, result)
            self.assertEqual(session.revision, 2)
            self.assertEqual(files, sorted(path.relative_to(session.output).as_posix() for path in session.output.rglob("*") if path.is_file()))
            view = dict(display=asdict(DisplayOptions()), camera=dict(position=(1, -2, 1),
                focal_point=(0, 0, 0), up=(0, 0, 1), parallel_scale=.4, parallel_projection=True, view_angle=30))
            saved = save_state(session, Path(directory) / "timeline.b3dstate", p2, view)
            restored, _, _ = load_state(saved, location)
            frame = dict(data, output=restored.output, history=restored.history,
                session_inputs=dict(scan_mesh=str(restored.scan_path), scan_scale=restored.scan_scale, scan_yaw=restored.scan_yaw))
            _, replay, _, _ = historical_scene(frame, 1)
            np.testing.assert_array_equal(replay.points, first.points)


if __name__ == "__main__":
    unittest.main()
