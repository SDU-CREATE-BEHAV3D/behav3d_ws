"""Optional mesh collision filter and bounded, source-based orientation search."""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial.transform import Rotation

from .print_targets import OrientedLineTargets


def subset(targets, indices):
    return OrientedLineTargets(*(np.asarray(values)[indices].copy() for values in (
        targets.start_points, targets.end_points, targets.start_z_dirs, targets.end_z_dirs)))


def ray_scene(vertices, faces):
    import open3d as o3d
    mesh = o3d.t.geometry.TriangleMesh(
        o3d.core.Tensor(np.asarray(vertices, np.float32)),
        o3d.core.Tensor(np.asarray(faces, np.uint32)))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(mesh)
    return scene


def closed_scene(vertices, faces):
    """Use solid containment only for connected components that are watertight."""
    import trimesh
    mesh = trimesh.Trimesh(vertices, faces, process=True)
    parts = mesh.split(only_watertight=True)
    if not len(parts):
        return None
    closed = trimesh.util.concatenate(parts)
    return ray_scene(closed.vertices, closed.faces)


class MeshChecker:
    """Cache FCL BVHs; test triangles, true surface clearance and closed solids."""
    def __init__(self, tool, scan_vertices, scan_faces):
        import fcl
        self.fcl, self.tool = fcl, tool
        self.scan_vertices = np.asarray(scan_vertices, float)
        def model(vertices, faces):
            value = fcl.BVHModel()
            value.beginModel(len(faces), len(vertices))
            value.addSubModel(np.asarray(vertices, float), np.asarray(faces, np.int32))
            value.endModel()
            return fcl.CollisionObject(value)
        self.scan_object = model(scan_vertices, scan_faces)
        self.tool_object = model(tool.vertices, tool.faces)
        self.scan_solid = closed_scene(scan_vertices, scan_faces)
        self.tool_solid = closed_scene(tool.vertices, tool.faces)
        self.pose_checks = 0

    @staticmethod
    def _inside(scene, points):
        if scene is None or not len(points):
            return False
        import open3d as o3d
        return bool(np.any(scene.compute_occupancy(
            o3d.core.Tensor(np.asarray(points, np.float32)), nsamples=3).numpy() > .5))

    def collides(self, position, axis, clearance_mm):
        self.pose_checks += 1
        self.last_detail = dict(reason="Clear", distance_mm=None)
        world_model = self.tool.world_transform(position, axis)
        self.tool_object.setTransform(self.fcl.Transform(world_model[:3, :3], world_model[:3, 3]))
        request = self.fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
        if self.fcl.collide(self.tool_object, self.scan_object, request, self.fcl.CollisionResult()):
            self.last_detail = dict(reason="Triangle intersection/contact", distance_mm=0.)
            return True
        if clearance_mm > 0:
            distance = self.fcl.distance(self.tool_object, self.scan_object,
                                         self.fcl.DistanceRequest(), self.fcl.DistanceResult())
            if distance <= clearance_mm * .001 + 1e-9:
                self.last_detail = dict(reason="Below minimum separation", distance_mm=float(distance * 1000))
                return True
            self.last_detail["distance_mm"] = float(distance * 1000)
        vertices = self.tool.vertices @ world_model[:3, :3].T + world_model[:3, 3]
        if self._inside(self.scan_solid, vertices):
            self.last_detail = dict(reason="Tool inside a closed scene component", distance_mm=0.)
            return True
        if self.tool_solid is not None:
            low, high = vertices.min(axis=0), vertices.max(axis=0)
            nearby = self.scan_vertices[np.all((self.scan_vertices >= low) & (self.scan_vertices <= high), axis=1)]
            local = (nearby - world_model[:3, 3]) @ world_model[:3, :3]
            if self._inside(self.tool_solid, local):
                self.last_detail = dict(reason="Scene inside a closed tool component", distance_mm=0.)
                return True
        return False

    def endpoint_collides(self, targets, parameters):
        """Check the whole tool only at the endpoint pose that generates the bead."""
        return self.collides(targets.end_points[0], targets.end_z_dirs[0],
                             parameters.collision_clearance_mm)


class GoalAttachment:
    """Project searched poses locally onto the source's goal component."""
    def __init__(self, vertices, faces):
        import open3d as o3d
        self.o3d = o3d
        self.vertices, self.faces = np.asarray(vertices, float), np.asarray(faces, int)
        self.scene = ray_scene(vertices, faces)
        edges = self.faces[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
        graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(vertices), len(vertices)))
        _, labels = connected_components(graph, directed=False)
        self.components = labels[self.faces[:, 0]]
        triangles = self.vertices[self.faces]
        normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        self.normals = normals / np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-20)

    def query(self, points):
        result = self.scene.compute_closest_points(self.o3d.core.Tensor(np.asarray(points, np.float32)))
        return (result["points"].numpy().astype(float), result["primitive_ids"].numpy().astype(int),
                result["primitive_uvs"].numpy())

    def rotate(self, targets, source, angle, parameters):
        self.last_rejection = "Goal projection rejected"
        _, source_face, _ = self.query([source])
        normal = self.normals[source_face[0]]
        rotation = Rotation.from_rotvec(normal * np.deg2rad(angle)).as_matrix()
        points = np.vstack((targets.start_points, targets.end_points))
        proposed = (points - source) @ rotation.T + source
        projected, faces, _ = self.query(proposed)
        # Reject folds/branch jumps rather than snapping through another wall.
        if np.any(self.components[faces] != self.components[source_face[0]]):
            self.last_rejection = "Different goal component"
            return None
        axes = np.vstack((targets.start_z_dirs, targets.end_z_dirs)) @ rotation.T
        axes -= np.sum(axes * self.normals[faces], axis=1)[:, None] * self.normals[faces]
        lengths = np.linalg.norm(axes, axis=1)
        if np.any(lengths < 1e-10):
            self.last_rejection = "Undefined goal tangent axis"
            return None
        axes /= lengths[:, None]
        original = np.vstack((targets.start_z_dirs, targets.end_z_dirs))
        if np.any(np.sum(axes * original, axis=1) < np.cos(np.deg2rad(parameters.collision_max_angle_deg)) - 1e-8):
            self.last_rejection = "Maximum orientation deviation exceeded"
            return None
        if parameters.clamp_to_cone and np.any(axes[:, 2] < np.cos(np.deg2rad(parameters.cone_deg)) - 1e-8):
            self.last_rejection = "Outside orientation cone"
            return None
        return OrientedLineTargets(projected[:1], projected[1:], axes[:1], axes[1:])


@dataclass(frozen=True)
class CollisionBatch:
    targets: object
    kept_indices: np.ndarray
    statistics: dict
    sources: object = None
    bead_widths: object = None


def filter_targets(targets, sources, checker, goal, parameters, escape=None):
    """Check final geometry; try 0,+step,-step,... and discard blocked sources."""
    kept, accepted, records = [], [], []
    total_checks = checker.pose_checks
    angles = list(np.arange(parameters.collision_angle_step_deg, parameters.collision_max_angle_deg + 1e-8,
                            parameters.collision_angle_step_deg))
    if parameters.collision_max_angle_deg > 0 and (not angles or angles[-1] < parameters.collision_max_angle_deg - 1e-8):
        angles.append(parameters.collision_max_angle_deg)
    for index in range(targets.count):
        nominal = subset(targets, [index])
        attempts = []
        def check(pose, angle, extra=None):
            collision = checker.endpoint_collides(pose, parameters)
            attempts.append(dict(angle_deg=float(angle), checked=True, collides=bool(collision),
                endpoint=pose.end_points[0].tolist(), axis=pose.end_z_dirs[0].tolist(),
                **getattr(checker, "last_detail", dict(reason="Collision" if collision else "Clear", distance_mm=None)),
                **(extra or {})))
            return collision
        chosen, used_angle, escaped = nominal, 0., False
        if check(nominal, 0):
            chosen = None
            for magnitude in angles:
                for angle in (magnitude, -magnitude):
                    trial = goal.rotate(nominal, sources[index], angle, parameters)
                    if trial is None:
                        attempts.append(dict(angle_deg=float(angle), checked=False,
                            reason=getattr(goal, "last_rejection", "Goal projection rejected")))
                    if trial is not None and not check(trial, angle):
                        chosen, used_angle = trial, float(angle)
                        break
                if chosen is not None:
                    break
            if (chosen is None and escape is not None and parameters.collision_goal_escape_enabled
                    and parameters.mode == "contour_heat_lift" and parameters.orientation_field_displacement):
                for trial, detail in escape.trials(nominal, sources[index], parameters):
                    angle = detail["angle_deg"]
                    if trial is None:
                        attempts.append(detail)
                    elif not check(trial, angle, {k: v for k, v in detail.items()
                                                 if k not in {"angle_deg", "endpoint", "axis"}}):
                        chosen, used_angle, escaped = trial, float(angle), True
                        break
        records.append(dict(candidate_index=index, accepted=chosen is not None,
                            reason="Recovered outside goal" if escaped else "Accepted" if chosen is not None else "No valid collision-free orientation",
                            goal_escape=escaped,
                            attempts=attempts, angle_deg=used_angle if chosen is not None else None))
        if chosen is not None:
            kept.append(index)
            accepted.append(chosen)
    result = (OrientedLineTargets(*(np.concatenate([getattr(item, name) for item in accepted])
                for name in ("start_points", "end_points", "start_z_dirs", "end_z_dirs")))
              if accepted else subset(targets, []))
    from .goal_escape import escape_statistics
    return CollisionBatch(result, np.asarray(kept, int), dict(
        checked=targets.count, rejected=targets.count - len(kept),
        rotated=sum(item["accepted"] and item["angle_deg"] != 0 for item in records),
        pose_checks=checker.pose_checks - total_checks, candidates=records, **escape_statistics(records)))
