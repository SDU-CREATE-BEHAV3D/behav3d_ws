"""Centroid-based translation, rotation and positive local-axis scaling."""
import numpy as np
from scipy.spatial.transform import Rotation


def placement_transform(values):
    matrix = np.asarray(values, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3], [0, 0, 0, 1]):
        raise ValueError("Placement must be a finite affine 4x4 matrix")
    linear = matrix[:3, :3]
    scale = np.linalg.norm(linear, axis=0)
    if np.any(scale <= 0) or np.linalg.det(linear) <= 0 or not np.allclose((linear / scale).T @ (linear / scale), np.eye(3), atol=1e-6):
        raise ValueError("Placement supports rotation and positive axis scales; shear and reflection are unsupported")
    return matrix.copy()


def placement_components(vertices, values):
    matrix = placement_transform(values)
    scale = np.linalg.norm(matrix[:3, :3], axis=0)
    center = np.asarray(vertices).mean(0)
    translation = (matrix[:3, 3] - center + matrix[:3, :3] @ center) * 1000
    angles = Rotation.from_matrix(matrix[:3, :3] / scale).as_euler("xyz", degrees=True)
    return translation, angles, scale


def placement_matrix(vertices, translation_mm=(0, 0, 0), rotation_deg=(0, 0, 0), scale=1.):
    scale = np.broadcast_to(np.asarray(scale, dtype=float), (3,))
    if not np.isfinite(scale).all() or np.any(scale <= 0):
        raise ValueError("Scale factors must be finite and positive")
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", rotation_deg, degrees=True).as_matrix() * scale
    center = np.asarray(vertices).mean(0)
    matrix[:3, 3] = center - matrix[:3, :3] @ center + np.asarray(translation_mm) * .001
    return matrix
