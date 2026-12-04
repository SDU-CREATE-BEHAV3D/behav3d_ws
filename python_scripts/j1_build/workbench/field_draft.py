"""Reopenable field definitions using the existing heat, gradient and phi tools."""
from pathlib import Path
import os
import uuid

import numpy as np
import open3d as o3d
import potpourri3d as pp3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from field_scan_loop_simulator_dds_v2 import subdivide_field_mesh_loop
from lib_scalar.compute_heat_field import normalize_scalar_field
from lib_scalar.compute_phi_mask import make_scan_scene, evaluate_fixed_pose
from lib_scalar.extract_phi_contour import extract_phi_contour
from lib_scalar.geometry import compute_vertex_scalar_gradient


from .placement import placement_matrix, placement_transform


class FieldDraft:
    def __init__(self, vertices, faces, source="", units_scale=.001):
        self.source_vertices = np.asarray(vertices, dtype=float).copy()
        self.source_faces = np.asarray(faces, dtype=np.int32).copy()
        self.source = str(source)
        self.units_scale = float(units_scale)
        self.vertices, self.faces = self.source_vertices.copy(), self.source_faces.copy()
        self.subdivision = 0
        self._transform = np.eye(4)
        self.seeds = set()
        self.t_coef = 2000.
        self.invert = False
        self.heat = self.distance = None
        self.computed = False
        self._solver = self._solver_t = None
        self._validate_geometry()

    def _validate_geometry(self):
        v, f = self.vertices, self.faces
        if v.ndim != 2 or v.shape[1] != 3 or not len(v) or not np.isfinite(v).all():
            raise ValueError("Goal vertices must be finite XYZ points")
        if f.ndim != 2 or f.shape[1] != 3 or not len(f) or f.min() < 0 or f.max() >= len(v):
            raise ValueError("Goal must contain valid indexed triangles")
        if len(np.unique(f)) != len(v):
            raise ValueError("Goal contains unreferenced vertices")
        area = np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1)
        if np.any(area <= 1e-18):
            raise ValueError("Goal contains degenerate triangles")

    @classmethod
    def from_mesh(cls, path, scale=.001):
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("Mesh scale must be positive")
        path = Path(path).expanduser().resolve()
        filename = str(path)
        if os.name == "nt":
            try:
                relative = os.path.relpath(path)
                if len(relative) < len(filename):
                    filename = relative
            except ValueError:
                pass
        mesh = o3d.io.read_triangle_mesh(filename)
        mesh.remove_duplicated_vertices()
        mesh.remove_duplicated_triangles()
        mesh.remove_degenerate_triangles()
        mesh.remove_unreferenced_vertices()
        return cls(np.asarray(mesh.vertices) * scale, np.asarray(mesh.triangles), path, scale)

    @classmethod
    def from_field(cls, path):
        with np.load(path, allow_pickle=False) as data:
            if "editor_version" in data:
                if int(data["editor_version"].item()) != 1:
                    raise ValueError("Unsupported field editor version")
                draft = cls(data["editor_source_vertices"], data["editor_source_faces"],
                            str(data["editor_source"].item()), float(data["editor_units_scale"].item()))
                draft.set_subdivision(int(data["editor_subdivision"].item()))
                draft.transform = placement_transform(data["editor_transform"])
                draft.seeds = set(data["seed_indices"].astype(int).tolist())
                draft.t_coef = float(data["t_coef"].item())
                draft.invert = bool(data["editor_invert"].item())
                draft.distance = data["heat_dist"].copy() / np.cbrt(np.linalg.det(draft.transform[:3, :3]))
                draft.computed = True
            else:
                vertices = data["field_vertices_scaled"] + data["offset_xyz"].reshape(1, 3)
                draft = cls(vertices, data["field_faces"], path, 1.)
                if "seed_indices" in data:
                    draft.seeds = set(data["seed_indices"].astype(int).tolist())
                elif "seed_level" in data and "field_vertices" in data:
                    level = float(data["seed_level"].reshape(-1)[0])
                    if np.isfinite(level):
                        draft.seeds = set(np.flatnonzero(data["field_vertices"][:, 2] < level).tolist())
                if "t_coef" in data and np.isfinite(data["t_coef"]).all():
                    draft.t_coef = float(data["t_coef"].reshape(-1)[0])
                draft.distance = data["heat_dist"].copy() if "heat_dist" in data else None
            draft.heat = data["heat_norm"].copy()
        if draft.heat.shape != (len(draft.vertices),) or not np.isfinite(draft.heat).all():
            raise ValueError("Saved heat does not match the editor mesh")
        return draft

    @property
    def transform(self):
        return self._transform

    @transform.setter
    def transform(self, values):
        matrix = placement_transform(values)
        before = np.linalg.norm(self._transform[:3, :3], axis=0)
        after = np.linalg.norm(matrix[:3, :3], axis=0)
        changed = not np.allclose(before / np.prod(before) ** (1 / 3), after / np.prod(after) ** (1 / 3), rtol=1e-10, atol=1e-12)
        self._transform = matrix
        if changed:
            self.invalidate()
            self._solver = self._solver_t = None

    @property
    def metric_vertices(self):
        scales = np.linalg.norm(self.transform[:3, :3], axis=0)
        return self.vertices * (scales / np.prod(scales) ** (1 / 3))

    @property
    def world_vertices(self):
        return self.vertices @ self.transform[:3, :3].T + self.transform[:3, 3]

    def invalidate(self):
        self.heat = self.distance = None
        self.computed = False

    def set_subdivision(self, level):
        if level not in (0, 1, 2):
            raise ValueError("Subdivision must be 0, 1 or 2")
        if level == self.subdivision:
            return
        # Seeds belong to the displayed topology, so never silently remap them.
        self.vertices, self.faces = subdivide_field_mesh_loop(self.source_vertices, self.source_faces, level)
        self.subdivision = level
        self.seeds.clear()
        self.invalidate()
        self._solver = self._solver_t = None
        self._validate_geometry()

    def paint_seed(self, index, radius_mm=0., operation="Toggle"):
        if not 0 <= index < len(self.vertices):
            raise ValueError("Seed index is outside the mesh")
        ids = np.array([index]) if radius_mm <= 0 else np.flatnonzero(
            np.linalg.norm(self.world_vertices - self.world_vertices[index], axis=1) <= radius_mm * .001)
        if operation == "Add":
            self.seeds.update(ids.tolist())
        elif operation == "Remove":
            self.seeds.difference_update(ids.tolist())
        else:
            self.seeds.symmetric_difference_update(ids.tolist())
        self.invalidate()

    def calculate(self, t_coef=2000., invert=False):
        if not np.isfinite(t_coef) or t_coef <= 0:
            raise ValueError("Heat time coefficient must be positive")
        seeds = np.array(sorted(self.seeds), dtype=np.int64)
        if not len(seeds) or seeds.min() < 0 or seeds.max() >= len(self.vertices):
            raise ValueError("Select at least one valid seed vertex")
        edges = self.faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
        graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(self.vertices),) * 2)
        count, labels = connected_components(graph, directed=False)
        missing = count - len(np.unique(labels[seeds]))
        if missing:
            raise ValueError(f"Select seeds in all connected components ({missing} still unseeded)")
        if self._solver is None or self._solver_t != t_coef:
            self._solver = pp3d.MeshHeatMethodDistanceSolver(self.metric_vertices, self.faces, t_coef=t_coef, use_robust=True)
            self._solver_t = t_coef
        distance = self._solver.compute_distance_multisource(seeds.tolist())
        if not np.isfinite(distance).all():
            raise ValueError("Heat solve produced non-finite distances")
        norm, low, high = normalize_scalar_field(distance)
        if high - low <= 1e-12:
            raise ValueError("The field is constant; select a smaller seed region")
        self.distance, self.heat = distance, 1 - norm if invert else norm
        self.t_coef, self.invert = t_coef, bool(invert)
        self.computed = True
        return self.heat

    def gradient(self):
        if self.heat is None:
            return np.empty((0, 3))
        vectors = compute_vertex_scalar_gradient(self.world_vertices, self.faces, self.heat)
        length = np.linalg.norm(vectors, axis=1)
        vectors /= np.maximum(length[:, None], 1e-12)
        return vectors

    def evaluate(self, scan_vertices, scan_faces, clearance_mm=0.):
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(scan_vertices),
                                        o3d.utility.Vector3iVector(scan_faces))
        scene, top = make_scan_scene(mesh)
        pose = evaluate_fixed_pose(scene, top, self.world_vertices, (0, 0, 0), clearance_mm * .001, 0.)
        points, lines = extract_phi_contour(self.world_vertices, self.faces, pose.phi, iso=0.)
        return pose, points, lines

    def save(self, destination, scan_vertices, scan_faces, clearance_mm=0.):
        if self.heat is None or not self.computed:
            raise ValueError("Calculate a field preview before saving")
        pose, _, lines = self.evaluate(scan_vertices, scan_faces, clearance_mm)
        if not len(lines):
            raise ValueError("The goal does not intersect the current scene at phi=0; adjust its placement")
        path = Path(destination).expanduser().resolve()
        if path.suffix.lower() != ".npz":
            raise ValueError("Save the field as an NPZ file")
        world = self.world_vertices
        path.parent.mkdir(parents=True, exist_ok=True)
        pending = path.with_name(path.stem + "." + uuid.uuid4().hex + ".pending.npz")
        try:
            np.savez_compressed(pending, field_vertices=world * 1000, field_vertices_scaled=world,
                field_vertices_world=world, field_faces=self.faces, field_scale=np.array([.001]),
                offset_xyz=np.zeros(3), heat_norm=self.heat,
                heat_dist=self.distance * np.cbrt(np.linalg.det(self.transform[:3, :3])) if self.distance is not None else np.full(len(world), np.nan),
                phi=pose.phi, viable=pose.viable.astype(np.uint8),
                seed_indices=np.array(sorted(self.seeds), dtype=np.int64), t_coef=np.array([self.t_coef]),
                clearance=np.array([clearance_mm * .001]), editor_version=np.array([1]),
                editor_source_vertices=self.source_vertices, editor_source_faces=self.source_faces,
                editor_source=self.source, editor_units_scale=np.array([self.units_scale]),
                editor_subdivision=np.array([self.subdivision]), editor_transform=self.transform,
                editor_invert=np.array([self.invert]), heat_method="Existing heat-method solver with explicit vertex seeds")
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)
        return path
