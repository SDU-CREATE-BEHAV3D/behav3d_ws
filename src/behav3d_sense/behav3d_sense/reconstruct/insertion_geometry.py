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
    """Surface distances in metres and the minimum cluster area in square metres."""

    change_distance_m: float = 0.007
    voxel_size_m: float = 0.004
    cluster_radius_m: float = 0.012
    min_cluster_voxels: int = 16
    min_cluster_span_m: float = 0.030
    tracking_distance_m: float = 0.007
    expected_radius_m: float = 0.035
    table_clearance_m: float = 0.005
    min_cluster_area_m2: float = 0.0
    front_band_m: float = 0.020
    cover_fraction: float = 0.85

    def __post_init__(self):
        distances = (
            self.change_distance_m,
            self.voxel_size_m,
            self.cluster_radius_m,
            self.min_cluster_span_m,
            self.tracking_distance_m,
            self.expected_radius_m,
            self.front_band_m,
        )
        if not all(np.isfinite(value) and value > 0.0 for value in distances):
            raise ValueError("Insertion distances must be finite and positive.")
        for name in ("table_clearance_m", "min_cluster_area_m2"):
            value = getattr(self, name)
            if not np.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative.")
        if not isinstance(self.min_cluster_voxels, (int, np.integer)) or self.min_cluster_voxels < 1:
            raise ValueError("min_cluster_voxels must be a positive integer.")
        if self.cluster_radius_m < self.voxel_size_m:
            raise ValueError("cluster_radius_m must be at least one voxel wide.")
        if not 0.0 < self.cover_fraction <= 1.0:
            raise ValueError("cover_fraction must be in (0, 1].")


@dataclass(frozen=True)
class InsertionSegmentation:
    insert_faces: np.ndarray
    new_faces: np.ndarray
    component_count: int
    new_face_groups: tuple[np.ndarray, ...] = ()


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


def table_foreground_mask(mesh, table_plane, clearance_m) -> np.ndarray:
    """Select triangles whose vertices are all above the calibrated table clearance."""
    triangles = np.asarray(mesh.triangles)
    if table_plane is None:
        return np.ones(len(triangles), dtype=bool)

    plane = np.asarray(table_plane, dtype=float)
    if plane.shape != (4,) or not np.isfinite(plane).all():
        raise ValueError("Table plane must contain four finite coefficients.")
    normal_length = np.linalg.norm(plane[:3])
    if not np.isfinite(normal_length) or normal_length == 0 or plane[2] == 0:
        raise ValueError("Table plane must have a nonzero normal with a vertical component.")
    plane = plane / normal_length
    if plane[2] < 0:
        plane = -plane

    heights = np.asarray(mesh.vertices) @ plane[:3] + plane[3]
    return np.all(heights[triangles] >= clearance_m, axis=1)


def _coherent_change(points, config, face_areas_m2):
    """Group changed faces by proximity of occupied voxel centres."""
    if len(points) < config.min_cluster_voxels:
        return ()

    keys, inverse = np.unique(
        np.floor(points / config.voxel_size_m).astype(np.int64),
        axis=0,
        return_inverse=True,
    )
    if len(keys) < config.min_cluster_voxels:
        return ()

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
    if face_areas_m2 is not None:
        areas = np.bincount(face_labels, weights=face_areas_m2, minlength=component_count)
        accepted &= areas >= config.min_cluster_area_m2
    return tuple(np.flatnonzero(face_labels == label) for label in np.flatnonzero(accepted))


def segment_insertions(
    previous,
    current,
    *,
    expected_segments_m,
    expected_radius_m=None,
    tracked_insert=None,
    table_plane=None,
    config=InsertionConfig(),
) -> InsertionSegmentation:
    """Split current triangles into newly added, previously tracked, and other surfaces.

    The meshes use the same frame and metre units. Expected deposition has
    shape (N, 2, 3), with coincident endpoints for dots. An empty array records
    an interval without deposition. None represents unknown deposition, which
    permits tracking but suppresses new detections. When supplied, the table
    plane uses coefficients (a, b, c, d) for ax + by + cz + d = 0 in the mesh
    frame. Candidate and tracked faces must sit entirely above the table clearance.
    The preceding full mesh stays available as evidence of observed geometry.
    """
    vertices = np.asarray(current.vertices)
    triangles = np.asarray(current.triangles)
    if not len(triangles) or not np.isfinite(vertices).all():
        raise ValueError("Current reconstruction must have finite vertices and triangles.")
    centres = vertices[triangles].mean(axis=1)
    above_table = table_foreground_mask(current, table_plane, config.table_clearance_m)
    new_faces = np.zeros(len(triangles), dtype=bool)
    tracked_faces = new_faces.copy()

    if tracked_insert is not None and tracked_insert.has_triangles() and np.any(above_table):
        tracked_faces[above_table] = (
            _surface_distances(centres[above_table], tracked_insert) <= config.tracking_distance_m
        )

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

    eligible = np.flatnonzero(above_table & ~expected & ~tracked_faces)
    if not len(eligible):
        return InsertionSegmentation(tracked_faces, new_faces, 0)

    distances = _surface_distances(centres[eligible], previous)
    changed = eligible[distances > config.change_distance_m]
    areas = None
    if config.min_cluster_area_m2 > 0:
        faces = vertices[triangles[changed]]
        normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
        areas = 0.5 * np.linalg.norm(normals, axis=1)
    groups = tuple(changed[group] for group in _coherent_change(centres[changed], config, areas))
    for group in groups:
        new_faces[group] = True
    return InsertionSegmentation(tracked_faces | new_faces, new_faces, len(groups), groups)
