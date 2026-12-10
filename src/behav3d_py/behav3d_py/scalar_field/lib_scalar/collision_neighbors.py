"""Retry blocked sources along their own contour branch without changing scalar rules."""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .contour_sampling import resample_contour
from .print_targets import OrientedLineTargets
from .contour_orientation import chains_from_graph
from .collision import CollisionBatch, filter_targets, subset


class ContourNeighbors:
    def __init__(self, points, lines, spacing_m):
        self.samples = resample_contour(points, lines, spacing_m)
        self.nodes = np.flatnonzero(self.samples.sample_mask)
        self.tree = cKDTree(self.samples.points[self.nodes]) if len(self.nodes) else None
        self.membership = {}
        self.chains = []
        for chain in chains_from_graph(self.samples.lines):
            selected = chain[self.samples.sample_mask[chain]]
            closed = len(chain) > 1 and chain[0] == chain[-1]
            if closed and len(selected) > 1 and selected[0] == selected[-1]:
                selected = selected[:-1]
            index = len(self.chains)
            self.chains.append((selected, closed))
            for position, node in enumerate(selected):
                self.membership.setdefault(int(node), []).append((index, position))
        a, b = self.samples.lines.T
        lengths = np.linalg.norm(self.samples.points[a] - self.samples.points[b], axis=1)
        n = len(self.samples.points)
        self.graph = coo_matrix((np.r_[lengths, lengths], (np.r_[a, b], np.r_[b, a])), shape=(n, n)).tocsr()

    def node(self, source):
        if self.tree is None:
            return None
        distance, index = self.tree.query(source)
        return int(self.nodes[index]) if distance < 1e-6 else None

    def neighbors(self, source, count):
        origin = self.node(source)
        membership = self.membership.get(origin, [])
        # A junction has no unique left/right continuation.
        if len(membership) != 1:
            return
        chain_index, position = membership[0]
        chain, closed = self.chains[chain_index]
        visited = {origin}
        for magnitude in range(1, count + 1):
            for step in (-magnitude, magnitude):
                index = position + step
                if not closed and not 0 <= index < len(chain):
                    continue
                node = int(chain[index % len(chain)])
                if node not in visited:
                    visited.add(node)
                    yield step, node, self.samples.points[node].copy()

    def separated(self, node, source, width, kept_sources, kept_widths, parameters):
        if not kept_sources:
            return True
        thresholds = (np.maximum(0., (np.asarray(kept_widths) + width) * .5 - parameters.overlap_mm * .001)
                      if parameters.width_mode == "field" else np.full(len(kept_sources), parameters.source_separation_mm * .001))
        distances = dijkstra(self.graph, directed=False, indices=node, limit=float(max(thresholds, default=0.)))
        for other, threshold in zip(kept_sources, thresholds):
            other_node = self.node(other)
            if other_node is None:
                raise ValueError("Retained source does not belong to the sampled contour")
            if other_node == node:
                return False
            if distances[other_node] < threshold - 1e-10:
                return False
        return True


def recover_neighbors(batch, nominal_targets, sources, widths, neighbors, build_target, checker, goal, parameters, escape=None):
    """Keep clear nominal sources first, then recover blocked slots in priority order."""
    kept = {int(index): [subset(batch.targets, [j]), sources[index].copy(), float(widths[index])]
            for j, index in enumerate(batch.kept_indices)}
    records = batch.statistics["candidates"]
    neighbor_checks = recovered = 0
    pose_checks = checker.pose_checks
    for index, record in enumerate(records):
        if index in kept:
            continue
        record["original_source"] = sources[index].tolist()
        options = list(neighbors.neighbors(sources[index], parameters.collision_neighbors_per_side))
        if not options:
            record["attempts"].append(dict(checked=False, angle_deg=0.,
                reason="No neighboring samples on an unambiguous contour branch"))
        for step, node, source in options:
            neighbor_checks += 1
            built = build_target(source)
            tag = dict(neighbor_step=int(step), source=source.tolist())
            if built is None:
                record["attempts"].append(dict(tag, checked=False, angle_deg=0., reason="Candidate mode rejected neighbor source"))
                continue
            targets, width = built
            entries = list(kept.values())
            if not neighbors.separated(node, source, width, [item[1] for item in entries], [item[2] for item in entries], parameters):
                record["attempts"].append(dict(tag, checked=False, angle_deg=0., reason="Neighbor source spacing"))
                continue
            trial = filter_targets(targets, source[None], checker, goal, parameters, escape)
            record["attempts"].extend(dict(item, **tag) for item in trial.statistics["candidates"][0]["attempts"])
            if not trial.targets.count:
                continue
            thresholds = (np.maximum(0., (np.array([item[2] for item in entries]) + width) * .5 - parameters.overlap_mm * .001)
                          if parameters.width_mode == "field" else np.full(len(entries), parameters.endpoint_separation_mm * .001))
            if entries and np.any(np.linalg.norm(np.array([item[0].end_points[0] for item in entries]) - trial.targets.end_points[0], axis=1) < thresholds):
                record["attempts"].append(dict(tag, checked=False, angle_deg=0., reason="Neighbor endpoint spacing"))
                continue
            kept[index] = [trial.targets, source, float(width)]
            chosen = trial.statistics["candidates"][0]
            record.update(accepted=True, reason=f"Recovered at contour neighbor {step:+d}",
                          angle_deg=chosen["angle_deg"], neighbor_step=int(step), selected_source=source.tolist(),
                          goal_escape=chosen.get("goal_escape", False))
            recovered += 1
            break
    indices = np.array(sorted(kept), int)
    targets = (OrientedLineTargets(*(np.concatenate([getattr(kept[i][0], name) for i in indices])
                for name in ("start_points", "end_points", "start_z_dirs", "end_z_dirs")))
               if len(indices) else subset(nominal_targets, []))
    from .goal_escape import escape_statistics
    statistics = dict(batch.statistics, rejected=len(records) - len(indices), neighbor_sources_tried=neighbor_checks,
        neighbor_recovered=recovered, pose_checks=batch.statistics["pose_checks"] + checker.pose_checks - pose_checks,
        rotated=sum(r["accepted"] and r["angle_deg"] != 0 for r in records), **escape_statistics(records))
    return CollisionBatch(targets, indices, statistics,
        np.array([kept[i][1] for i in indices]).reshape(-1, 3), np.array([kept[i][2] for i in indices]))


def build_neighbor_target(pipeline, source, parameters, pose, field_widths, contour_orientation, orientation_field):
    """Adapt one source through the existing candidate, orientation and rule helpers."""
    from .generate_print_points import _preview_candidate_geometry
    from .print_targets import build_candidate_segment_targets
    from .target_rules import apply_secondary_target_rules
    from .geometry import sample_vertex_scalar_on_surface
    mode = "gradient_lift" if parameters.mode in {"contour_tangent_lift", "contour_heat_lift"} else parameters.mode
    pair = _preview_candidate_geometry(source_point=source, mode=mode, lift_height=parameters.height_mm * .001,
        field_vertices_world=pose.field_vertices_world, field_faces=pipeline.field_faces, field_scalar=pipeline.field_scalar,
        walk_distance=parameters.walk_distance_mm * .001, walk_step=parameters.walk_step_mm * .001,
        walk_max_steps=parameters.walk_max_steps, walk_tangent_sign=parameters.tangent_sign,
        walk_start_fraction=parameters.walk_start_fraction, clamp_to_cone=parameters.clamp_to_cone,
        cone_max_tilt_deg=parameters.cone_deg, agent_phi_scalar=pose.phi)
    if pair is None:
        return None
    end, start = pair
    targets = build_candidate_segment_targets(candidate_points=end[None], segment_start_points=start[None],
        candidate_mode=mode, field_vertices_world=pose.field_vertices_world, field_faces=pipeline.field_faces,
        field_scalar=pipeline.field_scalar, tangent_sign=parameters.tangent_sign,
        clamp_to_cone=parameters.clamp_to_cone, cone_max_tilt_deg=parameters.cone_deg,
        orient_with_tangent=parameters.orient_with_tangent, fixed_z_dir=parameters.fixed_z_dir)
    if parameters.mode == "contour_tangent_lift":
        targets = pipeline.orientation_solver.lift(targets, contour_orientation, source[None],
            parameters.height_mm * .001, parameters.clamp_to_cone, parameters.cone_deg)
    elif parameters.mode == "contour_heat_lift" and parameters.orientation_field_displacement:
        base = OrientedLineTargets(source[None].copy(), source[None].copy(), targets.start_z_dirs.copy(), targets.start_z_dirs.copy())
        base = pipeline.heat_orientation_solver.orient(base, orientation_field, parameters.clamp_to_cone, parameters.cone_deg)
        targets = OrientedLineTargets(source[None].copy(), source[None] + parameters.height_mm * .001 * base.end_z_dirs,
                                      base.end_z_dirs.copy(), base.end_z_dirs.copy())
    if parameters.segment_start_offset_mm and mode == "gradient_lift":
        from .print_targets import offset_line_target_starts
        targets = offset_line_target_starts(targets, parameters.segment_start_offset_mm * .001)
    targets, _ = apply_secondary_target_rules(targets, candidate_mode=mode, bead_height_m=parameters.height_mm * .001,
        bead_separation_m=0, normal_continuity_rule=parameters.normal_continuity)
    if parameters.mode == "contour_heat_lift" and not parameters.orientation_field_displacement:
        targets = pipeline.heat_orientation_solver.orient(targets, orientation_field, parameters.clamp_to_cone, parameters.cone_deg)
    width = (float(sample_vertex_scalar_on_surface(query_points=source[None], mesh_vertices=pose.field_vertices_world,
        mesh_faces=pipeline.field_faces, vertex_scalar=field_widths)[0]) if field_widths is not None else parameters.width_mm * .001)
    return targets, width
