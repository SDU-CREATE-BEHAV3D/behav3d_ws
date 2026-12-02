"""Tool axes from arc-length averaging of outward contour co-normals."""
from dataclasses import dataclass

import numpy as np
import open3d as o3d

from lib_scalar.contour_sampling import resample_contour
from lib_scalar.geometry import compute_vertex_normals, clamp_vectors_to_cone
from lib_scalar.print_targets import OrientedLineTargets


def unit(vectors, fallback):
    length = np.linalg.norm(vectors, axis=1)
    result = np.array(fallback, copy=True)
    valid = length > 1e-10
    result[valid] = vectors[valid] / length[valid, None]
    return result


def chains_from_graph(lines):
    """Trace each branch independently; stop at endpoints and junctions."""
    neighbors = {}
    remaining = {tuple(sorted(map(int, edge))) for edge in lines}
    for a, b in remaining:
        neighbors.setdefault(a, set()).add(b)
        neighbors.setdefault(b, set()).add(a)

    def trace(start, following):
        chain = [start]
        previous, current = start, following
        while True:
            remaining.remove(tuple(sorted((previous, current))))
            chain.append(current)
            if current == start or len(neighbors[current]) != 2:
                return np.array(chain)
            following = next(node for node in neighbors[current] if node != previous)
            if tuple(sorted((current, following))) not in remaining:
                return np.array(chain)
            previous, current = current, following

    result = []
    for start in sorted(neighbors):
        if len(neighbors[start]) != 2:
            for following in sorted(neighbors[start]):
                if tuple(sorted((start, following))) in remaining:
                    result.append(trace(start, following))
    while remaining:
        result.append(trace(*min(remaining)))
    return result


@dataclass(frozen=True)
class Curve:
    points: np.ndarray
    arc: np.ndarray
    directions: np.ndarray
    outward: np.ndarray
    integral: np.ndarray
    closed: bool

    def locate(self, positions):
        positions = np.asarray(positions)
        s = np.mod(positions, self.arc[-1]) if self.closed else np.clip(positions, 0, self.arc[-1])
        edges = np.clip(np.searchsorted(self.arc, s, side="right") - 1, 0, len(self.arc) - 2)
        fractions = (s - self.arc[edges]) / np.diff(self.arc)[edges]
        points = self.points[edges] + fractions[:, None] * np.diff(self.points, axis=0)[edges]
        return points, edges

    def primitive(self, positions):
        """Integral of piecewise constant co-normals, including loop wrap."""
        if self.closed:
            turns = np.floor(positions / self.arc[-1])
            s = np.mod(positions, self.arc[-1])
        else:
            turns = np.zeros(len(positions))
            s = np.clip(positions, 0, self.arc[-1])
        edges = np.clip(np.searchsorted(self.arc, s, side="right") - 1, 0, len(self.arc) - 2)
        return (turns[:, None] * self.integral[-1] + self.integral[edges]
                + (s - self.arc[edges])[:, None] * self.directions[edges])


@dataclass(frozen=True)
class ContourDirections:
    points: np.ndarray
    vectors: np.ndarray
    tangents: np.ndarray
    valid: np.ndarray
    curves: tuple
    phi_gradients: np.ndarray
    window_m: float


class ContourOrientation:
    def __init__(self, vertices, faces):
        self.vertices, self.faces = np.array(vertices, copy=True), np.asarray(faces)
        self.normals = compute_vertex_normals(vertices, faces)
        triangles = self.vertices[self.faces]
        a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
        normals = np.cross(b - a, c - a)
        area = np.linalg.norm(normals, axis=1)
        normals = unit(normals, np.zeros_like(normals))
        self.gradient_basis = np.stack((np.cross(normals, c - b), np.cross(normals, a - c),
                                        np.cross(normals, b - a)), axis=1) / np.maximum(area[:, None, None], 1e-24)
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))

    def surface_frame(self, points, gradients):
        query = self.scene.compute_closest_points(o3d.core.Tensor(np.asarray(points, np.float32)))
        faces = query["primitive_ids"].numpy().astype(int)
        uv = query["primitive_uvs"].numpy()
        weights = np.c_[1 - uv.sum(axis=1), uv]
        normals = unit(np.sum(self.normals[self.faces[faces]] * weights[:, :, None], axis=1), np.zeros_like(points))
        gradient = gradients[faces].copy()
        gradient -= np.sum(gradient * normals, axis=1)[:, None] * normals
        return normals, unit(gradient, np.zeros_like(gradient))

    def directions_at(self, curve, positions, gradients, window_m):
        points, edges = curve.locate(positions)
        normals, _ = self.surface_frame(points, gradients)
        # At a mesh vertex the closest face can be across a sharp contour bend.
        # Keep the side reference of this branch segment, evaluated at its interior.
        outward = curve.outward[edges].copy()
        outward -= np.sum(outward * normals, axis=1)[:, None] * normals
        outward = unit(outward, np.zeros_like(outward))
        local = curve.directions[edges].copy()
        local -= np.sum(local * normals, axis=1)[:, None] * normals
        local = unit(local, outward)
        span = min(window_m, curve.arc[-1] * .5) if curve.closed else window_m
        averaged = (curve.primitive(positions + span * .5) - curve.primitive(positions - span * .5)
                    if span > 0 else local.copy())
        averaged -= np.sum(averaged * normals, axis=1)[:, None] * normals
        # Remove inward motion instead of flipping the complete average at bends.
        inward = np.minimum(np.sum(averaged * outward, axis=1), 0)
        averaged -= inward[:, None] * outward
        vectors = unit(averaged, local)
        valid = (np.linalg.norm(outward, axis=1) > .5) & (np.linalg.norm(vectors, axis=1) > .5)
        vectors[~valid] = 0
        return points, vectors, np.cross(vectors, normals), valid

    def solve(self, points, lines, phi, spacing_mm, window_mm):
        values = np.asarray(phi)[self.faces]
        finite = np.isfinite(values).all(axis=1)
        gradients = np.zeros((len(self.faces), 3))
        gradients[finite] = np.sum(self.gradient_basis[finite] * values[finite, :, None], axis=1)
        samples = resample_contour(points, lines, spacing_mm * .001)
        curves, displayed = [], []
        for chain in chains_from_graph(samples.lines):
            coords = samples.points[chain]
            lengths = np.linalg.norm(np.diff(coords, axis=0), axis=1)
            normals, outward = self.surface_frame((coords[:-1] + coords[1:]) * .5, gradients)
            directions = np.cross(normals, np.diff(coords, axis=0))
            directions *= np.where(np.sum(directions * outward, axis=1) < 0, -1, 1)[:, None]
            directions = unit(directions, outward)
            directions[np.linalg.norm(outward, axis=1) < .5] = 0
            curve = Curve(coords, np.r_[0., np.cumsum(lengths)], directions, outward,
                          np.vstack((np.zeros(3), np.cumsum(directions * lengths[:, None], axis=0))),
                          bool(chain[0] == chain[-1]))
            curves.append(curve)
            selected = samples.sample_mask[chain].copy()
            if curve.closed:
                selected[-1] = False
            displayed.append(self.directions_at(curve, curve.arc[selected], gradients, window_mm * .001))
        arrays = ([np.concatenate([item[i] for item in displayed]) for i in range(4)] if displayed else
                  [np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3)), np.zeros(0, bool)])
        return ContourDirections(*arrays, tuple(curves), gradients, window_mm * .001)

    def lift(self, targets, directions, sources, height_m, clamp=False, cone_deg=45.):
        """Use the source direction for both displacement and the bead axis."""
        base = OrientedLineTargets(sources.copy(), sources.copy(),
                                   targets.start_z_dirs.copy(), targets.start_z_dirs.copy())
        base = self.orient(base, directions, sources, clamp, cone_deg)
        return OrientedLineTargets(sources.copy(), sources + height_m * base.end_z_dirs,
                                   base.end_z_dirs.copy(), base.end_z_dirs.copy())

    def orient(self, targets, directions, sources, clamp=False, cone_deg=45.):
        if targets.count == 0 or not directions.curves:
            return targets
        vectors = targets.end_z_dirs.copy()
        for i, source in enumerate(sources):
            # Use the selected contour source, not a nearest branch at the lifted TCP.
            best = None
            for curve in directions.curves:
                segments = np.diff(curve.points, axis=0)
                fractions = np.clip(np.sum((source - curve.points[:-1]) * segments, axis=1)
                                    / np.maximum(np.sum(segments ** 2, axis=1), 1e-24), 0, 1)
                projected = curve.points[:-1] + fractions[:, None] * segments
                distances = np.sum((projected - source) ** 2, axis=1)
                edge = int(np.argmin(distances))
                if best is None or distances[edge] < best[0]:
                    best = (distances[edge], curve, curve.arc[edge] + fractions[edge] * np.diff(curve.arc)[edge])
            _, curve, position = best
            _, axis, _, valid = self.directions_at(curve, np.array([position]), directions.phi_gradients, directions.window_m)
            if valid[0]:
                vectors[i] = axis[0]
        # Keep the contour direction tangent to the goal at the actual endpoint.
        normals, _ = self.surface_frame(targets.end_points, directions.phi_gradients)
        vectors -= np.sum(vectors * normals, axis=1)[:, None] * normals
        vectors = unit(vectors, targets.end_z_dirs)
        if clamp:
            vectors = clamp_vectors_to_cone(vectors, max_tilt_deg=cone_deg, cone_axis=(0, 0, 1))
        return OrientedLineTargets(targets.start_points.copy(), targets.end_points.copy(), vectors.copy(), vectors)
