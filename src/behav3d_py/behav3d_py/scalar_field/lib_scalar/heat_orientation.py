"""Orient tool axes along heat flow from an initial vertex temperature field."""
from dataclasses import dataclass

import numpy as np
import open3d as o3d
import potpourri3d as pp3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .geometry import compute_vertex_normals, compute_vertex_scalar_gradient, clamp_vectors_to_cone
from .print_targets import OrientedLineTargets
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
        self.edges, incidence = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        self.boundary_vertices = np.unique(self.edges[incidence == 1])
        a, b = self.edges.T
        self.lengths = np.linalg.norm(self.vertices[a] - self.vertices[b], axis=1)
        graph = coo_matrix((np.ones(len(a)), (a, b)), shape=(len(vertices),) * 2)
        _, self.labels = connected_components(graph, directed=False)
        self.solvers = {}
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def solve(self, phi, iterations, boundary_seeds=False, boundary_seed_value=-1.0):
        n = len(self.vertices)
        phi = np.asarray(phi, dtype=float)
        if phi.shape != (n,):
            raise ValueError("Orientation phi must match the goal vertices")
        if not np.isfinite(boundary_seed_value):
            raise ValueError("Open-edge seed value must be finite")
        heat = np.full(n, np.nan)
        raw = np.zeros_like(self.vertices)
        seed_mask = np.isfinite(phi) & (phi <= 0)
        initial = np.zeros(n)
        initial[seed_mask] = 1.
        extra = self.boundary_vertices[np.isfinite(phi[self.boundary_vertices]) & (phi[self.boundary_vertices] > 0)] if boundary_seeds else np.empty(0, int)
        initial[extra] = boundary_seed_value
        seed_mask[extra] = True
        seeds = np.flatnonzero(seed_mask)
        if not len(seeds):
            return OrientationField(heat, raw, raw.copy(), seeds, np.zeros(n, bool))
        for component in np.unique(self.labels[seeds]):
            if component not in self.solvers:
                indices = np.flatnonzero(self.labels == component)
                mapping = np.full(n, -1, int)
                mapping[indices] = np.arange(len(indices))
                faces = mapping[self.faces[self.labels[self.faces[:, 0]] == component]]
                solver = pp3d.MeshVectorHeatSolver(self.vertices[indices], faces,
                    t_coef=self.coefficient, use_intrinsic_delaunay=True)
                self.solvers[component] = indices, mapping, faces, solver
            indices, mapping, faces, solver = self.solvers[component]
            temperatures = initial[indices]
            if np.all(temperatures == temperatures[0]):
                heat[indices] = temperatures[0]
                continue
            # Include every vertex, including zero-valued ones. Scalar extension
            # diffuses the signed data and an all-ones indicator, then divides
            # the results. This is the Vector Heat Method's normalized diffusion;
            # it is neither a distance solve nor fixed-temperature boundaries.
            scalar = solver.extend_scalar(list(range(len(indices))), temperatures.tolist())
            if not np.isfinite(scalar).all():
                raise ValueError("Orientation heat diffusion produced non-finite temperatures")
            heat[indices] = scalar
            # Follow heat flow, from hotter occupied vertices toward colder
            # available vertices, consistent with the previous outward axes.
            raw[indices] = -compute_vertex_scalar_gradient(self.vertices[indices], faces, scalar)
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
