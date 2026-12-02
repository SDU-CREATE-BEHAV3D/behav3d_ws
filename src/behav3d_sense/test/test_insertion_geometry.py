"""Small aligned surface fixtures for insertion segmentation."""

from dataclasses import dataclass

import numpy as np
import pytest

from behav3d_sense.reconstruct import insertion_geometry


@dataclass
class FixtureMesh:
    vertices: np.ndarray
    triangles: np.ndarray
    bounds: tuple

    def has_triangles(self):
        return bool(len(self.triangles))

    def __add__(self, other):
        return FixtureMesh(
            np.concatenate((self.vertices, other.vertices)),
            np.concatenate((self.triangles, other.triangles + len(self.vertices))),
            self.bounds + other.bounds,
        )


def _box(size, origin=(0, 0, 0), step=0.005):
    """Sample each box face with small triangles around known face centres."""
    lower = np.array(origin, dtype=float)
    upper = lower + size
    faces = []
    for axis in range(3):
        along, across = [index for index in range(3) if index != axis]
        positions = [
            np.linspace(lower[index], upper[index], max(2, round(size[index] / step) + 1))
            for index in (along, across)
        ]
        grid = np.column_stack([values.ravel() for values in np.meshgrid(*positions)])
        for normal in (lower[axis], upper[axis]):
            centres = np.empty((len(grid), 3))
            centres[:, axis] = normal
            centres[:, [along, across]] = grid
            faces.append(centres)
    points = np.concatenate(faces)
    offsets = np.array([[0, -0.0001, -0.0001], [0, 0.0002, -0.0001], [0, -0.0001, 0.0002]])
    vertices = (points[:, None] + offsets).reshape(-1, 3)
    triangles = np.arange(len(vertices)).reshape(-1, 3)
    return FixtureMesh(vertices, triangles, ((lower, upper),))


def _clay():
    return _box((0.08, 0.06, 0.12))


def _lintel():
    return _box((0.15, 0.04, 0.04), (0.03, 0.01, 0.12))


def _planned_bead():
    return _box((0.020, 0.020, 0.018), (0, 0, 0.12))


def _expected_bead():
    return np.array([[[0.005, 0.01, 0.125], [0.005, 0.01, 0.125]]])


@pytest.fixture
def segment(monkeypatch):
    def exact_box_distances(points, mesh):
        distances = []
        for lower, upper in mesh.bounds:
            # Absolute signed distance to the six box faces.
            offset = np.abs(points - (lower + upper) / 2) - (upper - lower) / 2
            outside = np.linalg.norm(np.maximum(offset, 0), axis=1)
            inside = np.minimum(np.max(offset, axis=1), 0)
            distances.append(np.abs(outside + inside))
        return np.min(distances, axis=0)

    monkeypatch.setattr(insertion_geometry, "_surface_distances", exact_box_distances)
    return insertion_geometry.segment_insertions


def test_same_surface_at_different_resolutions_does_not_trigger(segment):
    old = _box((0.08, 0.06, 0.12), step=0.04)
    result = segment(old, _clay(), expected_segments_m=[])
    assert result.component_count == 0
    assert not result.insert_faces.any()


def test_planned_bead_does_not_trigger(segment):
    old = _clay()
    result = segment(
        old, old + _planned_bead(), expected_segments_m=_expected_bead(), expected_radius_m=0.024
    )
    assert result.component_count == 0
    assert not result.insert_faces.any()


def test_deposition_envelope_covers_the_middle_of_a_segment(segment):
    old = _clay()
    bead = _box((0.07, 0.02, 0.02), (0.005, 0, 0.12))
    path = [[[0.005, 0.01, 0.12], [0.075, 0.01, 0.12]]]
    result = segment(old, old + bead, expected_segments_m=path, expected_radius_m=0.024)
    assert result.component_count == 0
    assert not result.insert_faces.any()


def test_insert_is_separated_from_clay_and_expected_bead(segment):
    old = _clay()
    printed = old + _planned_bead()
    result = segment(
        old, printed + _lintel(), expected_segments_m=_expected_bead(), expected_radius_m=0.024
    )
    assert result.component_count == 1
    assert np.array_equal(result.insert_faces, result.new_faces)
    assert not result.insert_faces[: len(printed.triangles)].any()
    assert result.insert_faces[len(printed.triangles) :].any()


def test_tracks_visible_insert_without_another_insertion_event(segment):
    clay = _clay()
    insert = _lintel()
    old = clay + insert
    result = segment(
        old,
        old + _planned_bead(),
        expected_segments_m=_expected_bead(),
        expected_radius_m=0.024,
        tracked_insert=insert,
    )
    assert result.component_count == 0
    assert not result.new_faces.any()
    assert np.all(result.insert_faces[len(clay.triangles) : len(old.triangles)])
    assert not result.insert_faces[len(old.triangles) :].any()


def test_unknown_deposition_preserves_tracking_but_suppresses_new_events(segment):
    clay = _clay()
    insert = _lintel()
    previous = clay + insert
    current = previous + _box((0.05, 0.05, 0.05), (0.25, 0, 0))
    result = segment(previous, current, expected_segments_m=None, tracked_insert=insert)
    assert result.component_count == 0
    assert not result.new_faces.any()
    assert np.any(result.insert_faces)
    assert not result.insert_faces[len(previous.triangles) :].any()


def test_small_isolated_change_is_ignored(segment):
    old = _clay()
    current = old + _box((0.01, 0.01, 0.01), (0.18, 0, 0))
    result = segment(old, current, expected_segments_m=[])
    assert result.component_count == 0
    assert not result.insert_faces.any()


def test_open3d_distances_query_triangle_interiors():
    o3d = pytest.importorskip("open3d")
    cube = o3d.geometry.TriangleMesh.create_box(0.08, 0.06, 0.12)
    queries = np.array([[0.04, 0.03, 0.12], [0.04, 0.03, 0.13]])
    np.testing.assert_allclose(
        insertion_geometry._surface_distances(queries, cube), [0, 0.01], atol=1e-6
    )
