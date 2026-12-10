"""Shared target generation used by desktop and ROS adapters; no DDS/Qt/ROS imports."""
from dataclasses import dataclass, replace
from time import perf_counter
import uuid
import numpy as np
from .loop_simulation import generate_step_candidates
from .print_targets import OrientedLineTargets, build_candidate_segment_targets, offset_line_target_starts
from .target_rules import apply_secondary_target_rules
from .batch_diagnostics import batch_accounting
from .target_settings import TargetSettings


@dataclass(frozen=True)
class TargetBatch:
    candidates: object
    targets: object
    rules: dict
    sources: np.ndarray
    bead_widths_m: np.ndarray
    metadata: dict
    timings: dict
    contour_orientation: object = None
    orientation_field: object = None
    collision_debug: object = None


class TargetPipeline:
    def __init__(self):
        self.orientation_solver = self.orientation_solver_key = None
        self.heat_orientation_solver = self.heat_orientation_key = None
        self.held_orientation = None
        self.held_orientation_metadata = {}
        self.collision_checker = self.collision_scan = self.collision_key = None
        self.collision_goal = self.collision_goal_vertices = None

    def generate(self, pose, contour, field_faces, field_scalar, parameters: TargetSettings, *,
                 goal_key, cycle, field_widths=None, refresh_orientation=False, tool=None, scan_mesh=None):
        parameters.validate()
        self.field_faces, self.field_scalar = field_faces, field_scalar
        input_metadata = {"field_sha256": goal_key}
        candidate_start = perf_counter()
        candidate_mode = "gradient_lift" if parameters.mode in {"contour_tangent_lift", "contour_heat_lift"} else parameters.mode
        generation_diagnostics = {}
        c = generate_step_candidates(
            contour, self.field_faces, pose.field_vertices_world, self.field_scalar, pose.phi,
            diagnostics=generation_diagnostics,
            mode=candidate_mode, beads_per_step=parameters.count,
            bead_separation_mm=parameters.source_separation_mm, bead_height_mm=parameters.height_mm,
            walk_distance_mm=parameters.walk_distance_mm, walk_step_mm=parameters.walk_step_mm,
            walk_max_steps=parameters.walk_max_steps, walk_tangent_sign=parameters.tangent_sign,
            walk_start_fraction=parameters.walk_start_fraction, clamp_to_cone=parameters.clamp_to_cone,
            cone_max_tilt_deg=parameters.cone_deg, contour_sample_spacing_mm=parameters.source_spacing_mm,
            field_bead_widths=field_widths, bead_overlap_mm=parameters.overlap_mm if field_widths is not None else 0,
        )
        targets = build_candidate_segment_targets(
            candidate_points=c.points, segment_start_points=c.segment_start_points,
            candidate_mode=candidate_mode, field_vertices_world=pose.field_vertices_world,
            field_faces=self.field_faces, field_scalar=self.field_scalar,
            tangent_sign=parameters.tangent_sign, clamp_to_cone=parameters.clamp_to_cone,
            cone_max_tilt_deg=parameters.cone_deg,
            orient_with_tangent=parameters.orient_with_tangent, fixed_z_dir=parameters.fixed_z_dir,
        )
        contour_orientation = None
        orientation_field = None
        orientation_seconds = 0.
        if parameters.mode == "contour_tangent_lift":
            from .contour_orientation import ContourOrientation
            orientation_start = perf_counter()
            solver_key = goal_key
            if self.orientation_solver_key != solver_key:
                self.orientation_solver = ContourOrientation(pose.field_vertices_world, self.field_faces)
                self.orientation_solver_key = solver_key
            contour_orientation = self.orientation_solver.solve(contour.contour_points, contour.contour_lines,
                pose.phi, parameters.source_spacing_mm, parameters.orientation_window_mm)
            targets = self.orientation_solver.lift(targets, contour_orientation, c.source_points,
                parameters.height_mm * .001, parameters.clamp_to_cone, parameters.cone_deg)
            c = replace(c, points=targets.end_points.copy(), segment_start_points=targets.start_points.copy())
            orientation_seconds = perf_counter() - orientation_start
            input_metadata["orientation"] = dict(source="Current phi contour; outward co-normal arc-length average",
                sample_count=len(contour_orientation.points), branch_count=len(contour_orientation.curves),
                averaging_window_mm=parameters.orientation_window_mm, application="source_displacement_before_rules")
        if parameters.mode == "contour_heat_lift":
            from .heat_orientation import HeatOrientation
            orientation_start = perf_counter()
            if (refresh_orientation or self.held_orientation is None
                    or (parameters.orientation_auto_update
                        and self.held_orientation_metadata.get("updated_at_cycle") != cycle)
                    or self.held_orientation_metadata.get("field_sha256") != input_metadata["field_sha256"]):
                key = (goal_key, parameters.orientation_heat_t)
                if self.heat_orientation_key != key:
                    self.heat_orientation_solver = HeatOrientation(pose.field_vertices_world, self.field_faces, parameters.orientation_heat_t)
                    self.heat_orientation_key = key
                computed = self.heat_orientation_solver.solve(pose.phi,
                    parameters.orientation_smoothing,
                    boundary_seeds=parameters.orientation_boundary_seeds,
                    boundary_seed_value=parameters.orientation_boundary_seed_value)
                version = uuid.uuid4().hex
                metadata = dict(source="Occupied goal vertices (finite phi <= 0)", seed_source="occupied_vertices", field_version=version,
                    field_sha256=goal_key, updated_at_cycle=cycle, seed_count=len(computed.seeds),
                    heat_time=parameters.orientation_heat_t, smoothing_iterations=parameters.orientation_smoothing, smoothing_strength=.5,
                    calculation="vector_heat_initial_temperature_v1", initial_occupied_temperature=1.,
                    initial_other_temperature=0., vector_direction="negative_temperature_gradient")
                extra = self.heat_orientation_solver.boundary_vertices
                metadata.update(boundary_seeds_enabled=parameters.orientation_boundary_seeds,
                    boundary_seed_value=parameters.orientation_boundary_seed_value,
                    boundary_seed_count=int(np.count_nonzero(np.isfinite(pose.phi[extra]) & (pose.phi[extra] > 0))) if parameters.orientation_boundary_seeds else 0)
                if parameters.orientation_boundary_seeds:
                    metadata.update(source="Occupied goal vertices plus active open-edge vertices",
                                    seed_source="occupied_vertices_and_open_edges")
                self.held_orientation, self.held_orientation_metadata = computed, metadata
            orientation_field = self.held_orientation
            if parameters.orientation_field_displacement:
                base = OrientedLineTargets(c.source_points.copy(), c.source_points.copy(),
                    targets.start_z_dirs.copy(), targets.start_z_dirs.copy())
                base = self.heat_orientation_solver.orient(base, orientation_field, parameters.clamp_to_cone, parameters.cone_deg)
                targets = OrientedLineTargets(c.source_points.copy(),
                    c.source_points + parameters.height_mm * .001 * base.end_z_dirs,
                    base.end_z_dirs.copy(), base.end_z_dirs.copy())
                c = replace(c, points=targets.end_points.copy(), segment_start_points=targets.start_points.copy())
            orientation_seconds = perf_counter() - orientation_start
            input_metadata["orientation"] = dict(self.held_orientation_metadata,
                application="source_displacement_before_rules" if parameters.orientation_field_displacement else "final_axes_only")
        if parameters.segment_start_offset_mm and candidate_mode == "gradient_lift":
            targets = offset_line_target_starts(targets, parameters.segment_start_offset_mm * .001)
        targets, rules = apply_secondary_target_rules(
            targets, candidate_mode=candidate_mode, bead_height_m=parameters.height_mm * 0.001,
            bead_separation_m=parameters.endpoint_separation_mm * 0.001,
            normal_continuity_rule=parameters.normal_continuity,
            bead_widths_m=c.bead_widths if field_widths is not None else None,
            bead_overlap_m=parameters.overlap_mm * 0.001 if field_widths is not None else 0,
        )
        keep = np.asarray(rules["kept_indices"], dtype=int)
        widths = (np.asarray(c.bead_widths)[keep].copy() if field_widths is not None else
                  np.full(targets.count, parameters.width_mm * 0.001))
        if orientation_field is not None and not parameters.orientation_field_displacement:
            orientation_start = perf_counter()
            targets = self.heat_orientation_solver.orient(targets, orientation_field, parameters.clamp_to_cone, parameters.cone_deg)
            orientation_seconds += perf_counter() - orientation_start
        collision_seconds = 0.
        collision_debug = None
        preview_sources = c.source_points[keep]
        if parameters.collision_enabled:
            collision_start = perf_counter()
            targets, keep, widths, statistics, preview_sources = self._check_collisions(
                targets, c.source_points, keep, widths, parameters, pose, input_metadata, tool, scan_mesh,
                contour, field_widths, contour_orientation, orientation_field)
            rules["collision"] = statistics
            rules["kept_indices"] = keep
            collision_seconds = perf_counter() - collision_start
            collision_debug = dict(tool=self.collision_checker.tool, candidates=statistics["candidates"])
        accounting = batch_accounting(parameters, generation_diagnostics, rules, targets.count)
        rules["batch_accounting"] = accounting
        input_metadata["batch_accounting"] = accounting
        return TargetBatch(c, targets, rules, preview_sources, widths, input_metadata,
            dict(candidates_s=perf_counter() - candidate_start, orientation_s=orientation_seconds, collision_s=collision_seconds),
            contour_orientation, orientation_field, collision_debug)

    def _check_collisions(self, targets, sources, keep, widths, parameters, pose, metadata, tool, scan_mesh,
                          contour, field_widths, contour_orientation, orientation_field):
        from .collision import MeshChecker, GoalAttachment, filter_targets
        from .target_rules import remove_close_endpoint_targets_with_indices
        if tool is None or scan_mesh is None:
            raise ValueError("Collision checking requires a tool model and current scan mesh")
        key = (tool.metadata["xacro_sha256"], tool.metadata["mesh_sha256"], tool.metadata["anchor"],
               tuple(tool.target_from_model.ravel()), tool.pose_frame_yaw_deg)
        if self.collision_scan is not scan_mesh or self.collision_key != key:
            self.collision_checker = MeshChecker(tool, np.asarray(scan_mesh.vertices), np.asarray(scan_mesh.triangles))
            self.collision_scan, self.collision_key = scan_mesh, key
        if self.collision_goal_vertices is not pose.field_vertices_world:
            self.collision_goal = GoalAttachment(pose.field_vertices_world, self.field_faces)
            self.collision_goal_vertices = pose.field_vertices_world
        collision_inputs = dict(tool.metadata, backend="FCL triangle BVH + watertight containment",
                                scope="Current scan, accepted beads and added scene meshes; bead-generating endpoint pose only",
                                evaluation="endpoint")
        escape = None
        escape_active = (parameters.collision_goal_escape_enabled and parameters.mode == "contour_heat_lift"
                         and parameters.orientation_field_displacement and orientation_field is not None)
        if escape_active:
            from .goal_escape import GoalEscape
            from .contour_sampling import resample_contour
            samples = resample_contour(contour.contour_points, contour.contour_lines, parameters.source_spacing_mm * .001).source_points
            zeros = np.zeros_like(samples)
            base = OrientedLineTargets(samples, samples, zeros, zeros)
            vectors = self.heat_orientation_solver.orient(base, orientation_field, False).end_z_dirs
            escape = GoalEscape(self.collision_goal, samples, vectors)
        collision_inputs["goal_escape"] = dict(enabled=parameters.collision_goal_escape_enabled, active=escape_active,
            radius_mm=parameters.collision_goal_escape_radius_mm, opposition_deg=parameters.collision_goal_escape_opposition_deg,
            max_offset_mm=parameters.collision_goal_escape_max_offset_mm)
        batch = filter_targets(targets, sources[keep], self.collision_checker, self.collision_goal, parameters, escape)
        if parameters.collision_retry_neighbors and batch.statistics["rejected"]:
            from .collision_neighbors import ContourNeighbors, recover_neighbors, build_neighbor_target
            neighbors = ContourNeighbors(contour.contour_points, contour.contour_lines, parameters.source_spacing_mm * .001)
            def build(source):
                return build_neighbor_target(self, source, parameters, pose, field_widths, contour_orientation, orientation_field)
            batch = recover_neighbors(batch, targets, sources[keep], widths, neighbors, build,
                                      self.collision_checker, self.collision_goal, parameters, escape)
        source_indices = keep.copy()
        selected_sources = batch.sources if batch.sources is not None else sources[keep][batch.kept_indices]
        widths = batch.bead_widths if batch.bead_widths is not None else widths[batch.kept_indices]
        keep = keep[batch.kept_indices]
        # A searched displacement can bring previously separated endpoints together.
        filtered, removed, final_keep = remove_close_endpoint_targets_with_indices(batch.targets,
            min_distance_m=parameters.endpoint_separation_mm * .001,
            bead_widths_m=widths if parameters.width_mode == "field" else None,
            bead_overlap_m=parameters.overlap_mm * .001 if parameters.width_mode == "field" else 0)
        statistics = dict(batch.statistics, endpoint_spacing_removed_after_search=removed)
        for i, record in enumerate(statistics["candidates"]):
            record["source_index"] = int(source_indices[i])
            if record["accepted"]:
                position = int(np.flatnonzero(batch.kept_indices == i)[0])
                record["retained"] = bool(position in final_keep)
                if not record["retained"]:
                    record["reason"] = "Removed by endpoint spacing after collision search"
            else:
                record["retained"] = False
        statistics["goal_escape_retained"] = sum(r["retained"] and r.get("goal_escape", False)
                                                 for r in statistics["candidates"])
        metadata["collision"] = dict(collision_inputs, statistics=statistics)
        return filtered, keep[final_keep], widths[final_keep], statistics, selected_sources[final_keep]

