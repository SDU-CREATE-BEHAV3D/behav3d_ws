"""Track the measured top of an insert as the print grows around and over it."""

from dataclasses import dataclass, replace

import numpy as np
import open3d as o3d
from scipy.ndimage import label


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


def _continuous_crown_span(crown, covered_probes):
    """Measure the longest connected clay strip at least two samples wide."""
    column_count = np.count_nonzero(crown.any(axis=0))
    if column_count < 4:
        return None

    covered = np.zeros_like(crown)
    covered[crown] = covered_probes
    strips = covered[:-1] & covered[1:]
    # Pairs in neighboring columns may shift one row while sharing a sample row.
    regions, count = label(strips, structure=np.ones((3, 3), dtype=bool))
    longest = max(
        (np.count_nonzero((regions == region).any(axis=0)) for region in range(1, count + 1)),
        default=0,
    )
    return longest / column_count


@dataclass(frozen=True)
class InsertionFront:
    component_id: int
    mesh: o3d.geometry.TriangleMesh
    lower: np.ndarray
    upper: np.ndarray
    probes: np.ndarray
    crown: np.ndarray
    covered_fraction: float | None = None
    crown_span_fraction: float | None = None
    covered: bool = False
    clearance_evidence: str | None = None

    @classmethod
    def register(cls, component_id, mesh, config):
        vertices = np.asarray(mesh.vertices)
        lower = vertices.min(axis=0)
        upper = vertices.max(axis=0)
        step = config.voxel_size_m
        # Sample along and across the head so the strip test also works for
        # inserts that are oblique in the robot coordinate frame.
        xy_centre = vertices[:, :2].mean(axis=0)
        centred = vertices[:, :2] - xy_centre
        _, axes = np.linalg.eigh(centred.T @ centred)
        along_across = axes[:, ::-1]
        local = centred @ along_across
        x, y = (
            (np.arange(np.floor(lo / step), np.floor(hi / step) + 1) + 0.5) * step
            for lo, hi in zip(local.min(axis=0), local.max(axis=0))
        )
        grid_x, grid_y = np.meshgrid(x, y)
        local_xy = np.column_stack((grid_x.ravel(), grid_y.ravel()))
        xy = local_xy @ along_across.T + xy_centre
        heights = _height_at(_raycast_scene(mesh), xy, upper[2] + step)
        observed = np.isfinite(heights)
        if np.any(observed):
            # Compare the upper portion of the insert. Exposed jambs and
            # undersides can remain below the next deposition area.
            rim_z = np.quantile(heights[observed], 0.95)
            observed &= heights >= rim_z - config.front_band_m
        probes = np.column_stack((xy[observed], heights[observed]))
        return cls(component_id, mesh, lower, upper, probes, observed.reshape(grid_x.shape))

    def matches(self, centroids, tolerance):
        within = (
            (centroids >= self.lower - tolerance) & (centroids <= self.upper + tolerance)
        ).all(axis=1)
        return np.mean(within) >= 0.8

    def observe_cover(self, clay_scene, above_z, config):
        if self.covered or clay_scene is None or len(self.probes) < 4:
            return self
        heights = _height_at(clay_scene, self.probes[:, :2], above_z)
        covered_probes = heights - self.probes[:, 2] >= config.change_distance_m
        fraction = float(np.mean(covered_probes))
        span = _continuous_crown_span(self.crown, covered_probes)
        evidence = None
        if fraction >= config.cover_fraction:
            evidence = "surface_area"
        elif span == 1.0:
            evidence = "crown_strip"
        return replace(
            self,
            covered_fraction=fraction,
            crown_span_fraction=span,
            covered=evidence is not None,
            clearance_evidence=evidence,
        )

    def report(self):
        return {
            "component_id": self.component_id,
            "active": not self.covered,
            "top_sample_count": len(self.probes),
            "covered_fraction": self.covered_fraction,
            "crown_span_fraction": self.crown_span_fraction,
            "clearance_evidence": self.clearance_evidence,
        }


def observe_front_coverage(fronts, clay, config):
    """Only measured overlying clay can retire a component."""
    if clay is None or not any(not front.covered for front in fronts):
        return fronts
    above_z = np.asarray(clay.vertices)[:, 2].max() + config.voxel_size_m
    scene = _raycast_scene(clay)
    return tuple(front.observe_cover(scene, above_z, config) for front in fronts)
