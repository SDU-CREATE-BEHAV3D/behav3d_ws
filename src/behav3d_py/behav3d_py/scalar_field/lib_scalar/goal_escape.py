"""Bounded out-of-surface rescue where nearby contour fronts converge."""
import numpy as np
from scipy.spatial import cKDTree

from .print_targets import OrientedLineTargets


def search_angles(step, maximum):
    values = list(np.arange(step, maximum + 1e-8, step))
    if maximum > 0 and (not values or values[-1] < maximum - 1e-8):
        values.append(maximum)
    return values


def escape_statistics(records):
    return dict(goal_escape_tried=sum(any(a.get("search") == "goal_escape" for a in r["attempts"]) for r in records),
                goal_escape_recovered=sum(r["accepted"] and r.get("goal_escape", False) for r in records))


class GoalEscape:
    """Use unclamped field directions for detection and the real tool for acceptance.

    Sources remain anchored to the contour. The endpoint stays one bead height
    along the new tool axis, preserving the top-referenced bead's base contact.
    The rescued endpoint is deliberately not projected back onto the goal.
    """
    def __init__(self, goal, points, vectors):
        self.goal = goal
        self.points = np.asarray(points, float)
        self.vectors = np.asarray(vectors, float)
        self.tree = cKDTree(self.points) if len(self.points) else None
        if len(self.points):
            _, faces, _ = goal.query(self.points)
            self.normals = goal.normals[faces]
            self.components = goal.components[faces]

    def opponent(self, source, parameters):
        if self.tree is None:
            return None
        distance, origin = self.tree.query(source)
        if distance > 1e-6:
            return None
        nearby = np.asarray(self.tree.query_ball_point(source, parameters.collision_goal_escape_radius_mm * .001), int)
        delta = self.points[nearby] - source
        lengths = np.linalg.norm(delta, axis=1)
        towards = delta / np.maximum(lengths[:, None], 1e-20)
        dots = self.vectors[nearby] @ self.vectors[origin]
        # Opposed directions must actually face one another across a gap.
        valid = ((lengths > 1e-6) & (self.components[nearby] == self.components[origin])
                 & (np.abs(self.normals[nearby] @ self.normals[origin]) > .5)
                 & (dots <= np.cos(np.deg2rad(parameters.collision_goal_escape_opposition_deg)))
                 & (towards @ self.vectors[origin] > .25)
                 & (np.sum(self.vectors[nearby] * -towards, axis=1) > .25))
        if not np.any(valid):
            return None
        selected = np.flatnonzero(valid)[np.argmin(lengths[valid])]
        return dict(opponent=self.points[nearby[selected]].tolist(),
                    front_distance_mm=float(lengths[selected] * 1000),
                    opposition_deg=float(np.degrees(np.arccos(np.clip(dots[selected], -1, 1)))))

    def trials(self, nominal, source, parameters):
        context = self.opponent(source, parameters)
        if context is None:
            return
        _, faces, _ = self.goal.query([source])
        face = faces[0]
        axis = nominal.end_z_dirs[0]
        normal = self.goal.normals[face].copy()
        normal -= np.dot(normal, axis) * axis
        length = np.linalg.norm(normal)
        if length < 1e-10:
            return
        normal /= length
        start_offset = np.linalg.norm(nominal.start_points[0] - source)
        for magnitude in search_angles(parameters.collision_angle_step_deg, parameters.collision_max_angle_deg):
            for angle in (magnitude, -magnitude):
                theta = np.deg2rad(angle)
                direction = np.cos(theta) * axis + np.sin(theta) * normal
                end = source + parameters.height_mm * .001 * direction
                projected, end_faces, _ = self.goal.query([end])
                offset = float(np.linalg.norm(end - projected[0]) * 1000)
                detail = dict(context, search="goal_escape", angle_deg=float(angle),
                              off_goal_mm=offset, endpoint=end.tolist(), axis=direction.tolist())
                reason = None
                if offset > parameters.collision_goal_escape_max_offset_mm + 1e-6:
                    reason = "Goal escape exceeds maximum offset"
                elif self.goal.components[end_faces[0]] != self.goal.components[face]:
                    reason = "Different goal component"
                elif parameters.clamp_to_cone and direction[2] < np.cos(np.deg2rad(parameters.cone_deg)) - 1e-8:
                    reason = "Outside orientation cone"
                if reason:
                    yield None, dict(detail, checked=False, reason=reason)
                else:
                    pose = OrientedLineTargets((source + start_offset * direction)[None], end[None],
                                               direction[None].copy(), direction[None].copy())
                    yield pose, detail


def escape_message(statistics):
    """One concise line only when a blocked source actually used this search."""
    if not statistics.get("goal_escape_tried", 0):
        return ""
    return (f"Goal escape · {statistics['goal_escape_tried']} blocked sources tried · "
            f"{statistics['goal_escape_recovered']} recovered · "
            f"{statistics.get('goal_escape_retained', statistics['goal_escape_recovered'])} kept")
