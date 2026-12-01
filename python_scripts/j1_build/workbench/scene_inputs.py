"""Validated, session-owned mesh inputs for the existing raycasting scene."""
import math
import os
from pathlib import Path
import shutil
import tempfile

import numpy as np

from field_scan_loop_simulator_dds_v2 import rotate_mesh_about_z_origin
from lib_scalar.geometry import load_triangle_mesh_legacy
from .state import file_hash


def load_scene_mesh(path, scale, yaw=0.0, transform=None):
    """Load a surface in world coordinates, applying explicit units and Z yaw."""
    if not math.isfinite(scale) or scale <= 0 or not math.isfinite(yaw):
        raise ValueError("Scene mesh scale must be positive and scale/yaw must be finite")
    mesh_path = Path(path)
    if os.name == "nt":
        # Open3D's STL reader rejects long absolute Windows filenames. A shorter
        # relative filename works without changing the process working directory.
        try:
            relative = os.path.relpath(mesh_path)
            if len(relative) < len(str(mesh_path)):
                mesh_path = Path(relative)
        except ValueError:
            pass  # Paths on another drive cannot be made relative to the CWD.
    mesh = load_triangle_mesh_legacy(mesh_path)
    if not np.isfinite(np.asarray(mesh.vertices)).all():
        raise ValueError("Scene mesh contains non-finite vertices")
    mesh.remove_degenerate_triangles()
    mesh.remove_duplicated_triangles()
    mesh.remove_unreferenced_vertices()
    if not mesh.has_triangles() or not mesh.get_surface_area() > 0:
        raise ValueError("Scene mesh has no usable triangle surface")
    mesh.scale(scale, center=(0, 0, 0))
    rotate_mesh_about_z_origin(mesh, yaw)
    if transform is not None:
        matrix = rigid_transform(transform)
        mesh.transform(matrix)
    return mesh


def rigid_transform(values):
    matrix = np.asarray(values, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("Placement must be a finite 4x4 matrix")
    if not np.allclose(matrix[3], [0, 0, 0, 1]) or not np.allclose(
            matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-6) or not np.isclose(
                np.linalg.det(matrix[:3, :3]), 1., atol=1e-6):
        raise ValueError("Placement must contain only rotation and translation")
    return matrix.copy()


def build_scene_base(scan_path, scale, yaw, records, exclude=None):
    base = load_scene_mesh(scan_path, scale, yaw)
    for index, record in enumerate(records):
        if index != exclude:
            base += load_scene_mesh(record["path"], record["scale"], record["yaw"], record.get("transform"))
    return base


def snapshot_scene_mesh(source, output, scale, yaw, cycle):
    """Copy once by content hash so later edits to the source cannot alter a run."""
    source = Path(source).expanduser().resolve()
    if source.suffix.lower() != ".stl":
        raise ValueError("Choose an STL file for the scene")
    folder = Path(output) / "inputs"
    folder.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".scene-", dir=folder) as directory:
        pending = Path(directory) / "mesh.stl"
        shutil.copyfile(source, pending)
        mesh = load_scene_mesh(pending, scale, yaw)
        digest = file_hash(pending)
        destination = folder / f"scene-{digest}.stl"
        if destination.exists():
            if file_hash(destination) != digest:
                raise ValueError("Stored scene mesh does not match its content hash")
        else:
            pending.replace(destination)
    record = dict(path=str(destination.resolve()), source_path=str(source), sha256=digest,
                  scale=scale, yaw=yaw, added_after_cycle=cycle)
    return mesh, record
