"""Track insertions and publish segmented meshes after TSDF reconstruction."""

from __future__ import annotations

import json
import math
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import open3d as o3d

from .insertion_geometry import InsertionConfig, segment_insertions, table_foreground_mask
from .insertion_front import InsertionFront, observe_front_coverage


def expected_deposition_radius_m(
    bead_width_mm: float, bead_height_mm: float, padding_m: float,
) -> float:
    """Bound a bead footprint around its nozzle target or deposition segment."""
    if not all(math.isfinite(value) for value in (bead_width_mm, bead_height_mm, padding_m)):
        raise ValueError("Bead dimensions and padding must be finite.")
    if min(bead_width_mm, bead_height_mm) <= 0 or padding_m < 0:
        raise ValueError("Bead dimensions must be positive and padding nonnegative.")
    return math.hypot(bead_width_mm / 2, bead_height_mm) / 1000 + padding_m


def _read_mesh(path: Path) -> o3d.geometry.TriangleMesh:
    if not path.is_file():
        raise FileNotFoundError(path)
    mesh = o3d.io.read_triangle_mesh(str(path))
    if not mesh.has_triangles() or not np.isfinite(np.asarray(mesh.vertices)).all():
        raise ValueError(f"Expected a finite surface mesh at {path}")
    return mesh


def _read_table_plane(mesh_path: Path) -> np.ndarray | None:
    try:
        table = json.loads((mesh_path.parent / "table_plane.json").read_text(encoding="utf-8"))
        plane = np.asarray(table["plane_model"], dtype=np.float64)
    except (OSError, ValueError, TypeError, KeyError):
        return None
    if plane.shape != (4,) or not np.isfinite(plane).all():
        return None
    normal_length = np.linalg.norm(plane[:3])
    if not np.isfinite(normal_length) or normal_length <= 0.0:
        return None
    plane /= normal_length
    if plane[2] < 0:
        plane = -plane
    if plane[2] < math.cos(math.radians(25)):
        return None
    return plane


def _face_subset(
    mesh: o3d.geometry.TriangleMesh, keep: np.ndarray,
) -> o3d.geometry.TriangleMesh | None:
    if not np.any(keep):
        return None
    subset = o3d.geometry.TriangleMesh(mesh)
    subset.remove_triangles_by_mask(~keep)
    subset.remove_unreferenced_vertices()
    return subset


def _merge_inserts(
    retained: o3d.geometry.TriangleMesh, new: o3d.geometry.TriangleMesh,
) -> o3d.geometry.TriangleMesh:
    # Open3D drops both color arrays if either mesh lacks colors. Give only the
    # uncolored mesh neutral gray so that the measured RGB samples survive.
    retained_colored = retained.has_vertex_colors()
    new_colored = new.has_vertex_colors()
    if retained_colored and not new_colored:
        new = o3d.geometry.TriangleMesh(new).paint_uniform_color([0.5, 0.5, 0.5])
    elif new_colored and not retained_colored:
        retained = o3d.geometry.TriangleMesh(retained).paint_uniform_color([0.5, 0.5, 0.5])
    return retained + new


def _write_scene(
    output_dir: Path,
    report: dict,
    clay: o3d.geometry.TriangleMesh | None,
    inserts: o3d.geometry.TriangleMesh | None,
    active_insert: o3d.geometry.TriangleMesh | None,
) -> None:
    """Publish a complete scan record in one rename on the capture filesystem."""
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".insertions-", dir=output_dir.parent) as temp:
        staging = Path(temp) / "insertion"
        staging.mkdir()
        for key, name, mesh in (
            ("clay_mesh", "clay.ply", clay),
            ("insert_mesh", "insert.ply", inserts),
            ("active_insert_mesh", "active_insert.ply", active_insert),
        ):
            report[key] = None
            if mesh is None:
                continue
            if not o3d.io.write_triangle_mesh(str(staging / name), mesh):
                raise OSError(f"Could not write {name}")
            report[key] = name
        (staging / "insertion.json").write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8",
        )
        staging.rename(output_dir)


class InsertionTracker:
    """Hold the last scan and the inserted surfaces observed earlier in a run."""

    def __init__(
        self,
        config: InsertionConfig = InsertionConfig(),
        *,
        trim_table: bool = False,
        event_meshes_only: bool = False,
    ):
        self.config = config
        self._trim_table = trim_table
        self._event_meshes_only = event_meshes_only
        self._previous_mesh: o3d.geometry.TriangleMesh | None = None
        self._previous_path: Path | None = None
        self._insert_mesh: o3d.geometry.TriangleMesh | None = None
        self._fronts: tuple[InsertionFront, ...] = ()
        self._frame_id: str | None = None
        self._table_plane: np.ndarray | None = None
        self._table_plane_source: Path | None = None
        self._last_event_report: Path | None = None

    def forget_baseline(self) -> None:
        """Break comparison across an interval for which a scan was unavailable."""
        self._previous_mesh = None
        self._previous_path = None

    def seed_baseline(self, mesh_path: str | Path, *, frame_id: str = "base") -> None:
        """Use an existing scan when resuming, without writing into its archive."""
        if frame_id == self._frame_id and self._previous_mesh is not None:
            return
        path = Path(mesh_path).resolve()
        mesh = _read_mesh(path)
        if frame_id != self._frame_id:
            self._insert_mesh = None
            self._fronts = ()
            self._table_plane = None
            self._table_plane_source = None
            self._last_event_report = None
        if self._trim_table and self._table_plane is None:
            self._table_plane = _read_table_plane(path)
            if self._table_plane is not None:
                self._table_plane_source = path.parent / "table_plane.json"
        self._frame_id = frame_id
        if not self._trim_table or self._table_plane is not None:
            self._previous_mesh = mesh
            self._previous_path = path

    def observe(
        self,
        mesh_path: str | Path,
        *,
        expected_segments_m: np.ndarray | None,
        expected_radius_m: float | None = None,
        frame_id: str = "base",
        output_dir: str | Path | None = None,
    ) -> dict:
        """Segment a completed reconstruction and persist its result locally.

        None denotes an unknown deposition interval. An empty (0, 2, 3) array
        denotes a scan pair with confirmed absence of deposition.
        """
        path = Path(mesh_path).resolve()
        destination = Path(output_dir) if output_dir is not None else path.parent / "insertion"
        if destination.exists() and (not destination.is_dir() or any(destination.iterdir())):
            raise FileExistsError(f"Insertion output already exists: {destination}")

        mesh = _read_mesh(path)
        same_frame = self._frame_id == frame_id
        previous = self._previous_mesh if same_frame else None
        known_insert = self._insert_mesh if same_frame else None
        table_plane = self._table_plane if same_frame else None
        plane_source = self._table_plane_source if same_frame else None
        if self._trim_table and table_plane is None:
            table_plane = _read_table_plane(path)
            if table_plane is not None:
                plane_source = path.parent / "table_plane.json"
        table_unknown = self._trim_table and table_plane is None
        result = segment_insertions(
            previous if not table_unknown else None,
            mesh,
            expected_segments_m=expected_segments_m if not table_unknown else None,
            expected_radius_m=expected_radius_m,
            tracked_insert=known_insert,
            table_plane=table_plane,
            config=self.config,
        )

        prior_fronts = self._fronts if same_frame else ()
        fronts = list(prior_fronts)
        new_faces = np.zeros_like(result.new_faces)
        new_component_count = 0
        triangles = np.asarray(mesh.triangles)
        vertices = np.asarray(mesh.vertices)
        for group in result.new_face_groups:
            centroids = vertices[triangles[group]].mean(axis=1)
            if any(front.matches(centroids, self.config.cluster_radius_m) for front in fronts):
                continue
            mask = np.zeros_like(new_faces)
            mask[group] = True
            front_mesh = _face_subset(mesh, mask)
            fronts.append(InsertionFront.register(len(fronts) + 1, front_mesh, self.config))
            new_faces[group] = True
            new_component_count += 1

        new_insert = _face_subset(mesh, new_faces)
        insert = known_insert
        if new_insert is not None:
            insert = new_insert if known_insert is None else _merge_inserts(known_insert, new_insert)
        if table_unknown:
            status = "table_unknown"
        elif previous is None:
            status = "baseline"
        elif expected_segments_m is None:
            status = "deposition_unknown"
        elif new_component_count:
            status = "insertion_detected"
        else:
            status = "no_insertion"
        detected = status == "insertion_detected"
        clay = None
        export_meshes = detected or not self._event_meshes_only
        if export_meshes or any(not front.covered for front in fronts):
            keep = ~result.insert_faces
            if table_plane is not None:
                keep &= table_foreground_mask(mesh, table_plane, self.config.table_clearance_m)
            clay = _face_subset(mesh, keep)

        tracked_fronts = observe_front_coverage(prior_fronts, clay, self.config)
        tracked_fronts += tuple(fronts[len(prior_fronts):])
        active_fronts = [front for front in tracked_fronts if not front.covered]
        active_insert = None
        for front in active_fronts:
            active_insert = front.mesh if active_insert is None else _merge_inserts(active_insert, front.mesh)

        last_event = self._last_event_report if same_frame else None
        if detected:
            last_event = destination.resolve() / "insertion.json"
        report = {
            "schema": "behav3d.insertion.v1",
            "status": status,
            "insertion_detected": detected,
            "orientation_update_active": bool(active_fronts),
            "active_insert_ids": [front.component_id for front in active_fronts],
            "insert_fronts": [front.report() for front in tracked_fronts],
            "new_component_count": new_component_count,
            "frame_id": frame_id,
            "coordinate_units": "m",
            "scan_mesh": str(path),
            "previous_scan_mesh": str(self._previous_path) if previous is not None else None,
            "expected_path_count": None if expected_segments_m is None else len(expected_segments_m),
            "expected_radius_m": float(
                self.config.expected_radius_m if expected_radius_m is None else expected_radius_m
            ),
            "observed_insert_triangle_count": int(np.count_nonzero(result.insert_faces)),
            "new_insert_triangle_count": int(np.count_nonzero(new_faces)),
            "parameters": asdict(self.config),
        }
        if self._trim_table:
            report["table_plane"] = table_plane.tolist() if table_plane is not None else None
            report["table_plane_source"] = str(plane_source) if plane_source is not None else None
        if self._event_meshes_only:
            report["last_insert_report"] = str(last_event) if last_event is not None else None
        _write_scene(
            destination,
            report,
            clay if export_meshes else None,
            insert if export_meshes else None,
            active_insert,
        )
        self._previous_path = None if table_unknown else path
        self._previous_mesh = None if table_unknown else mesh
        self._insert_mesh = insert
        self._fronts = tracked_fronts
        self._frame_id = frame_id
        self._table_plane = table_plane
        self._table_plane_source = plane_source
        self._last_event_report = last_event
        return report
