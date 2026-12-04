from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
import open3d as o3d
import yaml

from behav3d_sense.reconstruct import replay_insertions


def test_replay_prefers_only_colored_triangle_mesh_over_historic_stl(tmp_path):
    expected = []
    mesh = o3d.geometry.TriangleMesh.create_box()
    cloud = o3d.geometry.PointCloud(mesh.vertices).paint_uniform_color([1, 0, 0])
    for cycle in (1, 2, 3, 4):
        folder = tmp_path / "field_loop" / f"cycle_{cycle:04d}"
        reconstruction = folder / "scan" / "reconstruct"
        reconstruction.mkdir(parents=True)
        stl = reconstruction / "tsdf_surface_mesh.stl"
        ply = reconstruction / "tsdf_surface_mesh.ply"
        if cycle != 1:
            stl.touch()
        if cycle == 3:
            assert o3d.io.write_point_cloud(str(ply), cloud)
        else:
            if cycle == 4:
                mesh.paint_uniform_color([1, 0, 0])
            assert o3d.io.write_triangle_mesh(str(ply), mesh)
        expected.append((cycle, folder, stl if cycle in (2, 3) else ply))

    assert replay_insertions._cycle_meshes(tmp_path) == expected


class ReplayInsertionTests(unittest.TestCase):
    def test_inverse_export_transform_for_dots_and_segments(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "targets.yaml"
            path.write_text('targets:\n  - plane: "O(-20,10,30) Z(0,0,1)"\n', encoding="utf-8")
            origins = replay_insertions.load_expected_segments(
                path, target_yaw_deg=90.0, target_position_scale=1000.0,
            )
            np.testing.assert_allclose(origins, [[[0.01, 0.02, 0.03], [0.01, 0.02, 0.03]]])

            path.write_text(
                'segments:\n  - start: {plane: "O(-20,10,30) Z(0,0,1)"}\n'
                '    end: {plane: "O(-20,20,40) Z(0,0,1)"}\n',
                encoding="utf-8",
            )
            origins = replay_insertions.load_expected_segments(
                path, target_yaw_deg=90.0, target_position_scale=1000.0,
            )
            np.testing.assert_allclose(origins, [[[0.01, 0.02, 0.03], [0.02, 0.02, 0.04]]])

    def test_run_uses_preceding_archive_and_skips_cycle_gaps(self):
        class RecordingTracker:
            def __init__(self):
                self.calls = []

            def observe(self, mesh, **kwargs):
                self.calls.append((mesh, kwargs))
                if len(self.calls) == 1:
                    status = "baseline"
                elif kwargs["expected_segments_m"] is None:
                    status = "deposition_unknown"
                else:
                    status = "no_insertion"
                return {
                    "status": status,
                    "insertion_detected": False,
                    "orientation_update_active": False,
                    "active_insert_ids": [],
                }

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            archive = root / "capture"
            for cycle in (1, 2, 4):
                cycle_dir = archive / "field_loop" / f"cycle_{cycle:04d}"
                reconstruction = cycle_dir / "scan" / "reconstruct"
                reconstruction.mkdir(parents=True)
                (reconstruction / "tsdf_surface_mesh.stl").touch()
            first = archive / "field_loop" / "cycle_0001"
            (first / "candidates").mkdir()
            targets = first / "candidates" / "targets.yaml"
            targets.write_text('targets:\n  - plane: "O(-20,10,30) Z(0,0,1)"\n', encoding="utf-8")
            (first / "config").mkdir()
            config = first / "config" / "runtime.yaml"
            config.write_text(yaml.safe_dump({"print_field_oriented_sequence": {"ros__parameters": {
                "oriented_base_to_world_yaw_deg": 90.0,
                "candidate_target_position_scale": 1000.0,
                "candidate_bead_height_mm": 13.0,
                "candidate_bead_width_mm": 36.0,
            }}}), encoding="utf-8")
            tracker = RecordingTracker()
            args = SimpleNamespace(
                run_dir=archive, output_dir=root / "replay", frame_id="ur20_base_link",
                target_yaw_deg=None, target_position_scale=None, expected_radius_m=None,
            )
            _, records = replay_insertions._replay_run(tracker, args, padding_m=0.007)
            self.assertEqual([row["status"] for row in records], ["baseline", "no_insertion", "deposition_unknown"])
            self.assertEqual(records[1]["targets_yaml_path"], str(targets.resolve()))
            self.assertEqual(records[2]["interval_note"], "Non-consecutive archived scans")
            np.testing.assert_allclose(
                tracker.calls[1][1]["expected_segments_m"], [[[0.01, 0.02, 0.03], [0.01, 0.02, 0.03]]],
            )
            self.assertAlmostEqual(tracker.calls[1][1]["expected_radius_m"], 0.02920360331117452)
            self.assertIsNone(tracker.calls[2][1]["expected_segments_m"])


if __name__ == "__main__":
    unittest.main()
