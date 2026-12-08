"""Display-only tilt colors and spatial arrow sampling for the held field."""
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from scipy.spatial import cKDTree


TILT_TITLE = "Orientation tilt (degrees)"
TILT_COLORS = ("#008e86", "#f8f8f8", "#7c24ff")
TILT_CMAP = LinearSegmentedColormap.from_list("orientation_tilt", TILT_COLORS)


def open_edge_indices(faces):
    """Topological boundary edges; independent of scalar values and occupancy."""
    faces = np.asarray(faces)
    edges = np.vstack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    edges, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    return edges[counts == 1]


def spaced_vector_indices(points, vectors, active, spacing_m):
    """Greedily retain vertices separated in 3D, with fixed goal-wide priority."""
    if not np.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError("Vector display spacing must be finite and > 0")
    points, vectors = np.asarray(points), np.asarray(vectors)
    valid = (np.asarray(active, dtype=bool) & np.isfinite(points).all(axis=1)
             & np.isfinite(vectors).all(axis=1) & (np.linalg.norm(vectors, axis=1) > 1e-12))
    order = np.random.default_rng(0).permutation(len(points))
    indices = order[valid[order]]
    if not len(indices):
        return indices
    tree = cKDTree(points[indices])
    blocked = np.zeros(len(indices), dtype=bool)
    selected = []
    for i, index in enumerate(indices):
        if not blocked[i]:
            selected.append(index)
            blocked[tree.query_ball_point(points[index], spacing_m)] = True
    return np.sort(selected)


def signed_vertical_tilt(points, vectors):
    """Angle to +Z, signed along the goal's dominant horizontal direction.

    The horizontal PCA axis has its largest world component positive, giving
    +X for an XZ wall and +Y for a YZ wall. It is independent of the camera and
    face winding. Magnitudes include all three vector components. These are
    the displayed field vectors, before per-target cone/collision adjustments.
    Undefined or zero vectors have no color.
    """
    horizontal = np.asarray(points, dtype=float)[:, :2]
    centered = horizontal - horizontal.mean(axis=0)
    eigenvalues, axes = np.linalg.eigh(centered.T @ centered)
    axis = axes[:, -1] if eigenvalues[-1] > 1e-20 else np.array([1., 0.])
    if axis[np.argmax(np.abs(axis))] < 0:
        axis = -axis
    vectors = np.asarray(vectors, dtype=float)
    valid = np.isfinite(vectors).all(axis=1) & (np.linalg.norm(vectors, axis=1) > 1e-12)
    angles = np.full(len(vectors), np.nan)
    v = vectors[valid]
    magnitude = np.degrees(np.arctan2(np.linalg.norm(v[:, :2], axis=1), v[:, 2]))
    angles[valid] = np.where(v[:, :2] @ axis < 0, -magnitude, magnitude)
    return angles
