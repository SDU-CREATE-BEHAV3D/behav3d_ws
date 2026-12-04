"""Shared IAARC insertion tracking hooks for the existing print loops."""
from pathlib import Path
import numpy as np


class InsertionTrackingMixin:
    @staticmethod
    def _printed_deposition_paths(
        print_result: dict, *, segments: bool, scan_frame_id: str, scan_to_world_yaw_deg: float,
    ) -> np.ndarray | None:
        """Map completed print actions to deposition paths in the TSDF frame."""
        targets = print_result.get("printed_targets")
        printed = print_result.get("printed")
        size = 2 if segments else 1
        if not isinstance(printed, int) or not isinstance(targets, (list, tuple)):
            return None
        if print_result.get("skipped", 0) or len(targets) != size * printed:
            return None
        if not targets:
            return np.empty((0, 2, 3), dtype=np.float64)
        frames = {target.header.frame_id for target in targets}
        points = np.asarray([
            (target.pose.position.x, target.pose.position.y, target.pose.position.z)
            for target in targets
        ], dtype=np.float64)
        if not np.all(np.isfinite(points)):
            return None
        if frames == {"world"} and scan_frame_id != "world":
            if not np.isfinite(scan_to_world_yaw_deg) or abs(scan_to_world_yaw_deg) < 1e-12:
                return None
            angle = np.deg2rad(scan_to_world_yaw_deg)
            cosine, sine = np.cos(angle), np.sin(angle)
            points[:, :2] = points[:, :2] @ np.array([[cosine, -sine], [sine, cosine]])
        elif frames != {scan_frame_id}:
            return None
        if segments:
            return points.reshape(-1, 2, 3)
        return np.repeat(points[:, None, :], 2, axis=1)

    def _record_insertion(
        self, mesh_path: str, *, frame_id: str, expected_paths_m: np.ndarray | None,
        bead_width_mm: float | None, bead_height_mm: float | None, baseline_path: str,
    ) -> None:
        log = self.get_logger()
        try:
            from behav3d_sense.reconstruct.insertion import expected_deposition_radius_m
            from behav3d_sense.reconstruct.ros_insertion import ROSInsertionTracker

            if self._insertion_tracker is None:
                self._insertion_tracker = ROSInsertionTracker(self)
                if baseline_path:
                    self._insertion_tracker.seed_baseline(baseline_path, frame_id=frame_id)
            expected_radius_m = None
            if bead_width_mm is not None and bead_height_mm is not None:
                expected_radius_m = expected_deposition_radius_m(
                    bead_width_mm, bead_height_mm,
                    self._insertion_tracker.config.change_distance_m,
                )
            if not mesh_path:
                raise ValueError("Reconstruction returned no surface mesh.")
            report = self._insertion_tracker.observe(
                mesh_path,
                expected_segments_m=expected_paths_m,
                expected_radius_m=expected_radius_m,
                frame_id=frame_id,
            )
            report_path = Path(mesh_path).parent / "insertion" / "insertion.json"
            log.info(
                "[insertion] "
                f"status={report['status']} new_components={report['new_component_count']} "
                f"result='{report_path}'"
            )
        except Exception as exc:
            if self._insertion_tracker is not None:
                self._insertion_tracker.forget_baseline()
            log.warn(f"[insertion] No result for '{mesh_path}': {exc}")
