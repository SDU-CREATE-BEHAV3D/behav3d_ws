"""Track the measured top of an insert as the print grows around and over it."""

from dataclasses import dataclass, replace

import numpy as np
import open3d as o3d


def _raycast_scene(mesh):
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return scene


def _height_at(scene, xy, above_z):
    rays = np.zeros((len(xy), 6), dtype=np.float32)
    rays[:, :2] = xy
    rays[:, 2] = above_z
    rays[:, 5] = -1
    hits = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    return above_z - hits


@dataclass(frozen=True)
class InsertionFront:
    component_id: int
    mesh: o3d.geometry.TriangleMesh
    lower: np.ndarray
    upper: np.ndarray
    probes: np.ndarray
    covered_fraction: float | None = None
    covered: bool = False

    @classmethod
    def register(cls, component_id, mesh, config):
        vertices = np.asarray(mesh.vertices)
        lower = vertices.min(axis=0)
        upper = vertices.max(axis=0)
        step = config.voxel_size_m
        x, y = (
            (np.arange(np.floor(lo / step), np.floor(hi / step) + 1) + 0.5) * step
            for lo, hi in zip(lower[:2], upper[:2])
        )
        xy = np.column_stack([axis.ravel() for axis in np.meshgrid(x, y)])
        heights = _height_at(_raycast_scene(mesh), xy, upper[2] + step)
        observed = np.isfinite(heights)
        if np.any(observed):
            # Compare the upper portion of the insert. Exposed jambs and
            # undersides can remain below the next deposition area.
            rim_z = np.quantile(heights[observed], 0.95)
            observed &= heights >= rim_z - config.front_band_m
        probes = np.column_stack((xy[observed], heights[observed]))
        return cls(component_id, mesh, lower, upper, probes)

    def matches(self, centroids, tolerance):
        within = (
            (centroids >= self.lower - tolerance) & (centroids <= self.upper + tolerance)
        ).all(axis=1)
        return np.mean(within) >= 0.8

    def observe_cover(self, clay_scene, above_z, config):
        if self.covered or clay_scene is None or len(self.probes) < 4:
            return self
        heights = _height_at(clay_scene, self.probes[:, :2], above_z)
        fraction = float(np.mean(heights - self.probes[:, 2] >= config.change_distance_m))
        return replace(self, covered_fraction=fraction, covered=fraction >= config.cover_fraction)

    def report(self):
        return {
            "component_id": self.component_id,
            "active": not self.covered,
            "top_sample_count": len(self.probes),
            "covered_fraction": self.covered_fraction,
        }


def observe_front_coverage(fronts, clay, config):
    """Only measured overlying clay can retire a component."""
    if clay is None or not any(not front.covered for front in fronts):
        return fronts
    above_z = np.asarray(clay.vertices)[:, 2].max() + config.voxel_size_m
    scene = _raycast_scene(clay)
    return tuple(front.observe_cover(scene, above_z, config) for front in fronts)
