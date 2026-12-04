"""Display-only cycle reconstruction from saved targets; no DDS evaluation."""
from pathlib import Path

import numpy as np
import pyvista as pv
from scipy.spatial import ConvexHull

from field_scan_loop_simulator_dds_v2 import load_segment_targets_yaml, load_field_state_npz
from .scene_inputs import build_scene_base
from .target_frames import target_axes


def bead_vertices(width, height):
    """Low-resolution nominal rounded-cylinder surface, referenced at its top."""
    radius, rounding = width / 2, min(width, height) / 2
    angle = np.linspace(0, 2 * np.pi, 20, endpoint=False)
    rings = []
    for theta in np.linspace(-np.pi / 2, np.pi / 2, 9):
        z = np.sign(theta) * (height / 2 - rounding) + rounding * np.sin(theta)
        r = radius - rounding + rounding * np.cos(theta)
        rings.append(np.c_[r * np.cos(angle), r * np.sin(angle), np.full(len(angle), z - height / 2)])
    return np.vstack(rings)


def reconstruct_targets(output, history, cycle):
    """Build independent nominal beads, without computing their voxel union."""
    vertices, faces, origins, axes = [], [], [], []
    offset = 0
    templates = {}
    for record in history[:cycle]:
        targets = load_segment_targets_yaml(Path(output) / f"step_{record['cycle']:04d}/segments.yaml", position_scale=1000.)
        p = record["parameters"]
        widths = record.get("bead_widths_mm", [p["width_mm"]] * targets.count)
        if len(widths) != targets.count:
            raise ValueError("Historical widths do not match target count")
        for i in range(targets.count):
            key = (float(widths[i]), float(p["height_mm"]))
            if key not in templates:
                templates[key] = bead_vertices(key[0] * .001, key[1] * .001)
            template = templates[key]
            end, normal = targets.end_points[i], targets.end_z_dirs[i]
            positions, normals = [end], [normal]
            if p["deposit_mode"] == "line" and p["line_fraction"] > 0:
                fraction = p["line_fraction"]
                start = end - fraction * (end - targets.start_points[i])
                start_normal = normal + fraction * (targets.start_z_dirs[i] - normal)
                positions = [start, (start + end) / 2, end]
                normals = [start_normal, (start_normal + normal) / 2, normal]
            rotations = target_axes(normals)
            cloud = np.vstack([template @ rotation + position for rotation, position in zip(rotations, positions)])
            hull = ConvexHull(cloud)
            triangles = hull.simplices.copy()
            a, b, c = cloud[triangles[:, 0]], cloud[triangles[:, 1]], cloud[triangles[:, 2]]
            flip = np.sum(np.cross(b - a, c - a) * hull.equations[:, :3], axis=1) < 0
            triangles[flip] = triangles[flip][:, [0, 2, 1]]
            used, inverse = np.unique(triangles, return_inverse=True)
            vertices.append(cloud[used])
            faces.append(inverse.reshape(-1, 3) + offset)
            offset += len(used)
        points = np.stack((targets.start_points, targets.end_points), axis=1).reshape(-1, 3)
        z = np.stack((targets.start_z_dirs, targets.end_z_dirs), axis=1).reshape(-1, 3)
        origins.append(points)
        axes.append(z)
    if not vertices:
        return pv.PolyData(), np.empty((0, 3)), np.empty((0, 3))
    triangles = np.vstack(faces)
    mesh = pv.PolyData(np.vstack(vertices), np.c_[np.full(len(triangles), 3), triangles].ravel())
    return mesh, np.vstack(origins), np.vstack(axes)


def historical_scene(result, cycle):
    """Read the goal and static-object poses associated with the selected cycle."""
    history = result["history"]
    if not 0 <= cycle <= len(history):
        raise ValueError("Cycle is outside the visual history")
    record = history[max(0, cycle - 1)]
    metadata = record.get("inputs", {})
    output = Path(result["output"])
    field_path = output / metadata["field_snapshot"] if metadata.get("field_snapshot") else Path(metadata["field"])
    field = load_field_state_npz(field_path)
    records = [dict(item, path=str(output / item["path"])) for item in metadata.get("scene_meshes", [])]
    inputs = result["session_inputs"]
    base = build_scene_base(inputs["scan_mesh"], inputs["scan_scale"], inputs["scan_yaw"], records)
    frame = dict(result, field_vertices=field.field_vertices_scaled + np.asarray(field.offset_xyz),
                 field_faces=field.field_faces, heat=field.heat_norm,
                 scan_vertices=np.asarray(base.vertices), scan_faces=np.asarray(base.triangles))
    mesh, points, directions = reconstruct_targets(output, history, cycle)
    return frame, mesh, points, directions
