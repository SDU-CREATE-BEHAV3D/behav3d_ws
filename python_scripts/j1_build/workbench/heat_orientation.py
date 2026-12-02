"""Heat orientation seeded by occupied goal vertices for comparison."""
from dataclasses import dataclass

import numpy as np
import open3d as o3d
import potpourri3d as pp3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from lib_scalar.compute_heat_field import normalize_scalar_field
from lib_scalar.geometry import compute_vertex_normals, compute_vertex_scalar_gradient, clamp_vectors_to_cone
from lib_scalar.print_targets import OrientedLineTargets
from .contour_orientation import unit


@dataclass(frozen=True)
class OrientationField:
    heat: np.ndarray
    raw: np.ndarray
    vectors: np.ndarray
    seeds: np.ndarray
    active: np.ndarray


class HeatOrientation:
    def __init__(self, vertices, faces, coefficient):
        self.vertices, self.faces = np.array(vertices, copy=True), np.asarray(faces)
        self.coefficient = coefficient
        self.normals = compute_vertex_normals(vertices, faces)
        edges = np.vstack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
        self.edges = np.unique(np.sort(edges, axis=1), axis=0)
        a, b = self.edges.T
        self.lengths = np.linalg.norm(self.vertices[a] - self.vertices[b], axis=1)
        graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(len(vertices),) * 2)
        _, self.labels = connected_components(graph, directed=False)
        self.solvers = {}
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def solve(self, phi, iterations):
        n = len(self.vertices)
        phi = np.asarray(phi, dtype=float)
        if phi.shape != (n,):
            raise ValueError("Orientation phi must match the goal vertices")
        heat = np.full(n, np.nan)
        raw = np.zeros_like(self.vertices)
        seeds = np.flatnonzero(np.isfinite(phi) & (phi <= 0))
        if not len(seeds):
            return OrientationField(heat, raw, raw.copy(), seeds, np.zeros(n, bool))
        for component in np.unique(self.labels[seeds]):
            if component not in self.solvers:
                indices = np.flatnonzero(self.labels == component)
                mapping = np.full(n, -1, int)
                mapping[indices] = np.arange(len(indices))
                faces = mapping[self.faces[self.labels[self.faces[:, 0]] == component]]
                solver = pp3d.MeshHeatMethodDistanceSolver(self.vertices[indices], faces,
                    t_coef=self.coefficient, use_robust=True)
                self.solvers[component] = indices, mapping, faces, solver
            indices, mapping, faces, solver = self.solvers[component]
            chosen = seeds[self.labels[seeds] == component]
            if len(chosen) == len(indices):
                heat[indices] = 0.
                continue
            distance = solver.compute_distance_multisource(mapping[chosen].tolist())
            if not np.isfinite(distance).all():
                raise ValueError("Orientation heat solve produced non-finite distances")
            scalar, low, high = normalize_scalar_field(distance)
            if high - low <= 1e-12:
                continue
            heat[indices] = scalar
            raw[indices] = compute_vertex_scalar_gradient(self.vertices[indices], faces, scalar)
        raw = unit(raw, np.zeros_like(raw))
        active = np.isfinite(heat) & np.isfinite(phi) & (phi >= 0)
        vectors = raw.copy()
        a, b = self.edges.T
        keep = active[a] & active[b]
        a, b, lengths = a[keep], b[keep], self.lengths[keep]
        weights = 1 / np.maximum(lengths, 1e-12)
        neighbors = coo_matrix((np.r_[weights, weights], (np.r_[a, b], np.r_[b, a])), shape=(n, n)).tocsr()
        total = np.asarray(neighbors.sum(axis=1)).ravel()
        movable = active & (total > 0)
        for _ in range(iterations):
            average = neighbors @ vectors / np.maximum(total[:, None], 1e-12)
            mixed = .5 * vectors + .5 * average
            mixed -= np.sum(mixed * self.normals, axis=1)[:, None] * self.normals
            vectors[movable] = unit(mixed, vectors)[movable]
        return OrientationField(heat, raw, vectors, seeds, active)

    def orient(self, targets, field, clamp=False, cone_deg=45.):
        if targets.count == 0:
            return targets
        query = self.scene.compute_closest_points(o3d.core.Tensor(targets.end_points.astype(np.float32)))
        faces = self.faces[query["primitive_ids"].numpy().astype(int)]
        uv = query["primitive_uvs"].numpy()
        weights = np.c_[1 - uv.sum(axis=1), uv]
        vectors = np.sum(field.vectors[faces] * weights[:, :, None], axis=1)
        vectors[~np.isfinite(field.heat[faces]).all(axis=1)] = 0
        vectors = unit(vectors, targets.end_z_dirs)
        if clamp:
            vectors = clamp_vectors_to_cone(vectors, max_tilt_deg=cone_deg, cone_axis=(0, 0, 1))
        return OrientedLineTargets(targets.start_points.copy(), targets.end_points.copy(), vectors.copy(), vectors)
