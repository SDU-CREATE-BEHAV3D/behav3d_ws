"""Verify the persisted insertion handoff with real Open3D meshes."""

import json

import numpy as np
import open3d as o3d
import pytest

from behav3d_sense.reconstruct.insertion import InsertionTracker
from behav3d_sense.reconstruct.replay_insertions import main


def _surface(size, offset):
    mesh = o3d.geometry.TriangleMesh.create_box(*size)
    return mesh.translate(offset).subdivide_midpoint(4)


def _write(path, mesh):
    assert o3d.io.write_triangle_mesh(str(path), mesh)
    return path


def test_replay_writes_two_scan_frame_meshes(tmp_path):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    lintel = _surface((0.12, 0.04, 0.03), (0.20, 0.0, 0.06))
    wall.paint_uniform_color([0.6, 0.4, 0.2])
    lintel.paint_uniform_color([0.2, 0.4, 0.6])
    output = tmp_path / "replay"
    before = _write(tmp_path / "before.ply", wall)
    after = _write(tmp_path / "after.ply", wall + lintel)

    assert main(["pair", str(before), str(after), "--no-deposition", "--output-dir", str(output)]) == 0

    records = json.loads((output / "replay.json").read_text())["scans"]
    assert [row["status"] for row in records] == ["baseline", "insertion_detected"]
    report_path = output / records[1]["report_path"]
    report = json.loads(report_path.read_text())
    assert report["frame_id"] == "ur20_base_link"
    assert report["coordinate_units"] == "m"
    assert report["new_component_count"] == 1
    insert = o3d.io.read_triangle_mesh(str(report_path.parent / report["insert_mesh"]))
    clay = o3d.io.read_triangle_mesh(str(report_path.parent / report["clay_mesh"]))
    assert insert.has_triangles() and clay.has_triangles()
    assert insert.has_vertex_colors() and clay.has_vertex_colors()
    assert len(insert.triangles) + len(clay.triangles) == len((wall + lintel).triangles)
    assert np.asarray(insert.vertices)[:, 0].mean() > 0.20
    np.testing.assert_array_equal(np.asarray(insert.vertex_colors)[0], [0.2, 0.4, 0.6])
    np.testing.assert_array_equal(np.asarray(clay.vertex_colors)[0], [0.6, 0.4, 0.2])


@pytest.mark.parametrize("first_colored", [True, False])
def test_tracker_keeps_measured_colors_across_colored_and_uncolored_events(tmp_path, first_colored):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    right = _surface((0.12, 0.04, 0.03), (0.22, 0.0, 0.06))
    left = _surface((0.12, 0.04, 0.03), (-0.14, 0.0, 0.06))
    first_scan = wall + right
    second_scan = first_scan + left
    measured = [0.2, 0.4, 0.6]
    (first_scan if first_colored else second_scan).paint_uniform_color(measured)

    tracker = InsertionTracker(event_meshes_only=True)
    tracker.seed_baseline(_write(tmp_path / "baseline.ply", wall))
    for cycle, scan in enumerate((first_scan, second_scan), start=1):
        output = tmp_path / f"cycle{cycle}"
        event = tracker.observe(
            _write(tmp_path / f"scan{cycle}.ply", scan),
            expected_segments_m=np.empty((0, 2, 3)),
            output_dir=output,
        )
        assert event["insertion_detected"]

    insert = o3d.io.read_triangle_mesh(str(output / event["insert_mesh"]))
    assert insert.has_vertex_colors()
    vertices = np.asarray(insert.vertices)
    colors = np.asarray(insert.vertex_colors)
    for label, expected in (
        (vertices[:, 0] > 0.20, measured if first_colored else [0.5] * 3),
        (vertices[:, 0] < 0.00, [0.5] * 3 if first_colored else measured),
    ):
        assert np.any(label)
        np.testing.assert_allclose(
            colors[label], np.tile(expected, (np.count_nonzero(label), 1)), atol=0.5 / 255,
        )


def test_tracker_retains_insert_across_normal_print_and_unknown_interval(tmp_path):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    lintel = _surface((0.12, 0.04, 0.03), (0.20, 0.0, 0.06))
    bead = _surface((0.026, 0.026, 0.012), (0.05, 0.01, 0.08))
    scan = wall + lintel
    tracker = InsertionTracker()
    baseline = _write(tmp_path / "before.ply", wall)
    tracker.seed_baseline(baseline)
    tracked = tracker.observe(
        _write(tmp_path / "object.ply", scan),
        expected_segments_m=np.empty((0, 2, 3)),
        output_dir=tmp_path / "cycle1",
    )
    deposit = np.array([[[0.063, 0.023, 0.08], [0.063, 0.023, 0.08]]])
    second = tracker.observe(
        _write(tmp_path / "deposit.ply", scan + bead),
        expected_segments_m=deposit,
        output_dir=tmp_path / "cycle2",
    )
    third = tracker.observe(
        _write(tmp_path / "unknown.ply", scan + bead),
        expected_segments_m=None,
        output_dir=tmp_path / "cycle3",
    )
    assert tracked["insertion_detected"]
    assert second["status"] == "no_insertion"
    assert third["status"] == "deposition_unknown"
    assert third["insert_mesh"] == "insert.ply"
    assert not (tmp_path / "insertion").exists()
    tracker.forget_baseline()
    fourth = tracker.observe(
        _write(tmp_path / "next.ply", scan + bead),
        expected_segments_m=deposit,
        output_dir=tmp_path / "cycle4",
    )
    assert fourth["status"] == "baseline"
    assert fourth["insert_mesh"] == "insert.ply"


def test_failed_export_keeps_prior_scan_and_output(tmp_path):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    before = _write(tmp_path / "before.ply", wall)
    second = _write(tmp_path / "second.ply", wall)
    tracker = InsertionTracker()
    tracker.seed_baseline(before)
    occupied = tmp_path / "occupied"
    occupied.mkdir()
    (occupied / "keep").touch()

    with pytest.raises(FileExistsError):
        tracker.observe(second, expected_segments_m=None, output_dir=occupied)
    report = tracker.observe(second, expected_segments_m=None, output_dir=tmp_path / "ok")
    assert report["previous_scan_mesh"] == str(before)
    assert list(occupied.iterdir()) == [occupied / "keep"]

def _table_plane(scan, offset=0.0):
    (scan.parent / "table_plane.json").write_text(json.dumps({"plane_model": [0, 0, 1, offset]}))


def test_trimmed_tracker_writes_split_meshes_on_events_and_active_geometry_each_cycle(tmp_path):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    table = _surface((0.50, 0.30, 0.002), (-0.05, -0.10, -0.002))
    lintel = _surface((0.12, 0.04, 0.03), (0.20, 0.0, 0.06))
    tracker = InsertionTracker(trim_table=True, event_meshes_only=True)
    no_print = np.empty((0, 2, 3))
    before = _write(tmp_path / "before.ply", wall + table)
    _table_plane(before)
    baseline = tracker.observe(before, expected_segments_m=None, output_dir=tmp_path / "before")
    assert baseline["status"] == "baseline"
    assert list((tmp_path / "before").iterdir()) == [tmp_path / "before/insertion.json"]

    after_folder = tmp_path / "next_scan"
    after_folder.mkdir()
    after_path = _write(after_folder / "after.ply", wall + table + lintel)
    _table_plane(after_path, offset=0.20)
    event = tracker.observe(after_path, expected_segments_m=no_print, output_dir=tmp_path / "after")
    assert event["status"] == "insertion_detected"
    assert event["table_plane"] == [0, 0, 1, 0]
    assert event["clay_mesh"] == "clay.ply" and event["insert_mesh"] == "insert.ply"
    clay = o3d.io.read_triangle_mesh(str(tmp_path / "after" / event["clay_mesh"]))
    assert clay.has_triangles()
    assert np.asarray(clay.vertices)[:, 2].min() >= 0.005

    settled = _write(after_folder / "settled.ply", wall + table + lintel)
    repeat = tracker.observe(settled, expected_segments_m=no_print, output_dir=tmp_path / "repeat")
    assert repeat["status"] == "no_insertion"
    assert repeat["clay_mesh"] is None and repeat["insert_mesh"] is None
    assert repeat["last_insert_report"] == str(tmp_path / "after/insertion.json")
    assert repeat["orientation_update_active"]
    assert repeat["active_insert_mesh"] == "active_insert.ply"
    assert {file.name for file in (tmp_path / "repeat").iterdir()} == {
        "active_insert.ply", "insertion.json",
    }


@pytest.mark.parametrize(
    ("cover_depth", "clearance_evidence"),
    [(0.04, "surface_area"), (0.012, "crown_strip")],
)
def test_front_clears_after_overprinting_and_stays_clear_when_white_side_reappears(
    tmp_path, cover_depth, clearance_evidence,
):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    frame = _surface((0.12, 0.04, 0.03), (0.22, 0.0, 0.06))
    faces = np.asarray(frame.vertices)[np.asarray(frame.triangles)]
    side_faces = np.all(np.isclose(faces[:, :, 0], 0.34), axis=1)
    white_side = o3d.geometry.TriangleMesh(frame)
    white_side.remove_triangles_by_mask(~side_faces)
    white_side.remove_unreferenced_vertices()
    white_side.paint_uniform_color([0.95, 0.95, 0.95])
    frame.remove_triangles_by_mask(side_faces)
    frame.remove_unreferenced_vertices()
    clay_colour = [0.6, 0.4, 0.2]
    wall.paint_uniform_color(clay_colour)
    frame.paint_uniform_color(clay_colour)
    partial = _surface((0.04, 0.04, 0.015), (0.22, 0.0, 0.09)).paint_uniform_color(clay_colour)
    split_cover = (
        _surface((0.05, 0.012, 0.015), (0.22, 0.01, 0.09))
        + _surface((0.05, 0.012, 0.015), (0.29, 0.01, 0.09))
    ).paint_uniform_color(clay_colour)
    cover_offset = (0.22, (0.04 - cover_depth) / 2, 0.09)
    cover = _surface((0.12, cover_depth, 0.015), cover_offset).paint_uniform_color(clay_colour)
    other_frame = _surface((0.12, 0.04, 0.03), (0.22, 0.12, 0.06)).paint_uniform_color(clay_colour)
    no_print = np.empty((0, 2, 3))
    deposit = np.array([[[0.22, 0.02, 0.09], [0.34, 0.02, 0.09]]])
    tracker = InsertionTracker(event_meshes_only=True)
    observations = (
        (wall, no_print, [], False),
        (wall + frame, no_print, [1], True),
        (wall, no_print, [1], False),
        (wall + frame + partial, deposit, [1], False),
        (wall + frame + split_cover, deposit, [1], False),
        (wall + cover, deposit, [], False),
        (wall + cover + white_side, no_print, [], False),
        (wall + cover + white_side + other_frame, no_print, [2], True),
    )
    for cycle, (mesh, paths, active_ids, event) in enumerate(observations):
        destination = tmp_path / f"result-{cycle}"
        report = tracker.observe(
            _write(tmp_path / f"scan-{cycle}.ply", mesh),
            expected_segments_m=paths,
            output_dir=destination,
        )
        assert report["active_insert_ids"] == active_ids
        assert report["orientation_update_active"] is bool(active_ids)
        assert report["insertion_detected"] is event
        assert (destination / "active_insert.ply").exists() is bool(active_ids)
        if cycle >= 5:
            assert report["insert_fronts"][0]["clearance_evidence"] == clearance_evidence


def test_trimmed_tracker_requests_table_before_establishing_baseline(tmp_path):
    wall = _surface((0.20, 0.05, 0.08), (0.0, 0.0, 0.0))
    scan = _write(tmp_path / "scan.ply", wall)
    tracker = InsertionTracker(trim_table=True, event_meshes_only=True)
    no_print = np.empty((0, 2, 3))
    missing = tracker.observe(scan, expected_segments_m=no_print, output_dir=tmp_path / "missing")
    assert missing["status"] == "table_unknown"
    assert missing["table_plane"] is None
    _table_plane(scan)
    available = tracker.observe(scan, expected_segments_m=no_print, output_dir=tmp_path / "available")
    assert available["status"] == "baseline"
    assert available["previous_scan_mesh"] is None
