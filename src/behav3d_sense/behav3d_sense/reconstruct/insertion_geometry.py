"""Segment added surface geometry in consecutive, aligned TSDF meshes.

The masks index the current mesh's triangles. A surface comparison cannot
identify a material or distinguish newly visible geometry from an insertion.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class InsertionConfig:
    """Surface-distance and clustering settings, in metres."""

    change_distance_m: float = 0.007
    voxel_size_m: float = 0.004
    cluster_radius_m: float = 0.012
    min_cluster_voxels: int = 16
    min_cluster_span_m: float = 0.030
    tracking_distance_m: float = 0.007
    expected_radius_m: float = 0.035

    def __post_init__(self):
        distances = (
            self.change_distance_m,
            self.voxel_size_m,
            self.cluster_radius_m,
            self.min_cluster_span_m,
            self.tracking_distance_m,
            self.expected_radius_m,
        )
        if not all(np.isfinite(value) and value > 0.0 for value in distances):
            raise ValueError("Insertion distances must be finite and positive.")
        if not isinstance(self.min_cluster_voxels, (int, np.integer)) or self.min_cluster_voxels < 1:
            raise ValueError("min_cluster_voxels must be a positive integer.")
        if self.cluster_radius_m < self.voxel_size_m:
            raise ValueError("cluster_radius_m must be at least one voxel wide.")


@dataclass(frozen=True)
class InsertionSegmentation:
    insert_faces: np.ndarray
    new_faces: np.ndarray
    component_count: int


def _surface_distances(points, mesh):
    """Measure distance to the triangle surface, including triangle interiors."""
    import open3d as o3d

    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    positions = o3d.core.Tensor(points, dtype=o3d.core.Dtype.Float32)
    return scene.compute_distance(positions).numpy()


def _within_deposition_envelope(points, segments, radius_m):
    within = np.zeros(len(points), dtype=bool)
    for start, end in segments:
        axis = end - start
        squared_length = float(axis @ axis)
        relative = points - start
        if squared_length > 0.0:
            fraction = np.clip(relative @ axis / squared_length, 0.0, 1.0)
            relative = relative - fraction[:, None] * axis
        within |= np.einsum("ij,ij->i", relative, relative) <= radius_m**2
    return within


def _coherent_change(points, config):
    """Group changed faces by proximity of occupied voxel centres."""
    if len(points) < config.min_cluster_voxels:
        return np.zeros(len(points), dtype=bool), 0

    keys, inverse = np.unique(
        np.floor(points / config.voxel_size_m).astype(np.int64),
        axis=0,
        return_inverse=True,
    )
    if len(keys) < config.min_cluster_voxels:
        return np.zeros(len(points), dtype=bool), 0

    centres = (keys + 0.5) * config.voxel_size_m
    pairs = cKDTree(centres).query_pairs(config.cluster_radius_m, output_type="ndarray")
    neighbours = coo_matrix(
        (np.ones(len(pairs), dtype=bool), (pairs[:, 0], pairs[:, 1])),
        shape=(len(centres), len(centres)),
    ).tocsr()
    component_count, labels = connected_components(neighbours, directed=False)

    counts = np.bincount(labels, minlength=component_count)
    face_labels = labels[inverse.reshape(-1)]
    lower = np.full((component_count, 3), np.inf)
    upper = np.full((component_count, 3), -np.inf)
    np.minimum.at(lower, face_labels, points)
    np.maximum.at(upper, face_labels, points)
    spans = np.max(upper - lower, axis=1)
    accepted = (counts >= config.min_cluster_voxels) & (spans >= config.min_cluster_span_m)
    return accepted[face_labels], int(np.count_nonzero(accepted))


def segment_insertions(
    previous,
    current,
    *,
    expected_segments_m,
    expected_radius_m=None,
    tracked_insert=None,
    config=InsertionConfig(),
) -> InsertionSegmentation:
    """Split current triangles into newly added, previously tracked, and other surfaces.

    The meshes use the same frame and metre units. Expected deposition has
    shape (N, 2, 3), with coincident endpoints for dots. An empty array records
    an interval without deposition. None represents unknown deposition, which
    permits tracking but suppresses new detections.
    """
    vertices = np.asarray(current.vertices)
    triangles = np.asarray(current.triangles)
    if not len(triangles) or not np.isfinite(vertices).all():
        raise ValueError("Current reconstruction must have finite vertices and triangles.")
    centres = vertices[triangles].mean(axis=1)
    new_faces = np.zeros(len(triangles), dtype=bool)
    tracked_faces = new_faces.copy()

    if tracked_insert is not None and tracked_insert.has_triangles():
        tracked_faces = _surface_distances(centres, tracked_insert) <= config.tracking_distance_m

    if expected_segments_m is None:
        return InsertionSegmentation(tracked_faces, new_faces, 0)

    segments = np.asarray(expected_segments_m, dtype=float)
    if segments.size == 0:
        segments = np.empty((0, 2, 3))
    if segments.ndim != 3 or segments.shape[1:] != (2, 3) or not np.isfinite(segments).all():
        raise ValueError("Expected deposition must be a finite (N, 2, 3) array.")
    radius = config.expected_radius_m if expected_radius_m is None else float(expected_radius_m)
    if not np.isfinite(radius) or radius <= 0.0:
        raise ValueError("Expected deposition radius must be finite and positive.")

    expected = _within_deposition_envelope(centres, segments, radius)
    # Separate newly printed clay even when it touches an existing insert.
    tracked_faces &= ~expected
    if previous is None or not previous.has_triangles():
        return InsertionSegmentation(tracked_faces, new_faces, 0)

    eligible = np.flatnonzero(~expected & ~tracked_faces)
    if not len(eligible):
        return InsertionSegmentation(tracked_faces, new_faces, 0)

    distances = _surface_distances(centres[eligible], previous)
    changed = eligible[distances > config.change_distance_m]
    coherent, component_count = _coherent_change(centres[changed], config)
    new_faces[changed[coherent]] = True
    return InsertionSegmentation(tracked_faces | new_faces, new_faces, component_count)
