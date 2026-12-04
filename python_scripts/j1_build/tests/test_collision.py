"""Triangle collisions, clearance, bounded search, live calibration and state inputs."""
from dataclasses import replace
from pathlib import Path
import json
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import trimesh

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
ROOT, _ = paths()
from workbench.config import InputOptions, Parameters, DisplayOptions, SimulationOptions
from workbench.collision import MeshChecker, GoalAttachment, filter_targets
from workbench.tool_geometry import ToolGeometry, resolve_xacro
from workbench.session import Session
from workbench.state import save_state, load_state


def tool(vertices, faces):
    return ToolGeometry(np.asarray(vertices, float), np.asarray(faces, int), np.eye(4), Path(), Path(), {})


def planar_target():
    from lib_scalar.print_targets import OrientedLineTargets
    target = OrientedLineTargets(np.array([[0., 0, 0]]), np.array([[0., 0, .02]]),
                                 np.array([[0., 0, 1]]), np.array([[0., 0, 1]]))
    v = np.array([[-.1, 0, -.1], [.1, 0, -.1], [.1, 0, .1], [-.1, 0, .1]])
    f = np.array([[0, 1, 2], [0, 2, 3]])
    return target, GoalAttachment(v, f), v[:, 2]


class AxisChecker:
    def __init__(self):
        self.pose_checks = 0

    def endpoint_collides(self, targets, parameters):
        self.pose_checks += 1
        return targets.end_z_dirs[0, 0] < .2


class CollisionTests(unittest.TestCase):
    def test_face_crossing_without_near_vertices(self):
        a = np.array([[-1., -1, 0], [1, -1, 0], [0, 1, 0]])
        b = np.array([[0., -.5, -1], [0, -.5, 1], [0, .5, 1]])
        checker = MeshChecker(tool(a, [[0, 1, 2]]), b, [[0, 1, 2]])
        self.assertTrue(checker.collides(np.zeros(3), [0, 0, 1], 0))
        self.assertGreater(np.linalg.norm(a[:, None] - b, axis=2).min(), .5)

    def test_true_surface_separation_and_contact(self):
        a = np.array([[0., 0, 0], [.01, 0, 0], [0, .01, 0]])
        checker = MeshChecker(tool(a, [[0, 1, 2]]), a + [0, 0, .003], [[0, 1, 2]])
        self.assertFalse(checker.collides(np.zeros(3), [0, 0, 1], 2.9))
        self.assertTrue(checker.collides(np.zeros(3), [0, 0, 1], 3.))
        self.assertTrue(checker.collides([0, 0, .003], [0, 0, 1], 0))

    def test_closed_containment_in_either_direction(self):
        large = trimesh.creation.box(extents=(.1, .1, .1))
        small = trimesh.creation.box(extents=(.01, .01, .01))
        for a, b in ((large, small), (small, large)):
            checker = MeshChecker(tool(a.vertices, a.faces), b.vertices, b.faces)
            self.assertTrue(checker.collides(np.zeros(3), [0, 0, 1], 0))

    def test_source_search_and_cone_and_no_search(self):
        target, goal, phi = planar_target()
        parameters = Parameters(collision_enabled=True, collision_angle_step_deg=5,
                                collision_max_angle_deg=30, clamp_to_cone=True, cone_deg=30)
        result = filter_targets(target, target.start_points, AxisChecker(), goal, parameters)
        self.assertEqual(result.statistics["rotated"], 1)
        self.assertEqual(abs(result.statistics["candidates"][0]["angle_deg"]), 15)
        np.testing.assert_allclose(result.targets.start_points, target.start_points, atol=1e-8)
        np.testing.assert_allclose(result.targets.end_points[:, 1], 0, atol=1e-8)
        np.testing.assert_allclose(result.targets.end_points / .02, result.targets.end_z_dirs, atol=1e-6)
        for p in (replace(parameters, cone_deg=10), replace(parameters, collision_max_angle_deg=0)):
            rejected = filter_targets(target, target.start_points, AxisChecker(), goal, p)
            self.assertEqual(rejected.targets.count, 0)
            self.assertEqual(rejected.statistics["rejected"], 1)

    def test_clear_pose_is_not_modified(self):
        target, goal, phi = planar_target()
        class Clear(AxisChecker):
            def endpoint_collides(self, targets, parameters):
                self.pose_checks += 1
                return False
        result = filter_targets(target, target.start_points, Clear(), goal, Parameters())
        np.testing.assert_array_equal(result.targets.end_points, target.end_points)
        self.assertEqual(result.statistics["rotated"], 0)

    def test_search_projects_to_goal_without_distance_tolerance_rejection(self):
        target, goal, _ = planar_target()
        target.end_points[0, 1] = .01
        # Reprojection needs 10 mm, exceeding the removed 2 mm distance gate.
        result = filter_targets(target, target.start_points, AxisChecker(), goal,
                                Parameters(collision_max_angle_deg=30))
        self.assertEqual(result.targets.count, 1)
        self.assertEqual(result.statistics["rotated"], 1)
        np.testing.assert_allclose(result.targets.end_points[:, 1], 0, atol=1e-8)

    def test_real_mesh_search_finds_clear_pose_or_discards(self):
        target, goal, phi = planar_target()
        body = trimesh.creation.box(extents=(.008, .008, .04))
        body.apply_translation([0, 0, .02])
        obstacle = trimesh.creation.box(extents=(.004, .02, .004))
        obstacle.apply_translation([0, 0, .045])
        checker = MeshChecker(tool(body.vertices, body.faces), obstacle.vertices, obstacle.faces)
        p = Parameters(deposit_mode="dot", collision_clearance_mm=.5, clamp_to_cone=True, cone_deg=30)
        self.assertTrue(checker.endpoint_collides(target, p))
        result = filter_targets(target, target.start_points, checker, goal, p)
        self.assertEqual(result.statistics["rotated"], 1)
        self.assertFalse(checker.endpoint_collides(result.targets, p))
        attempts = result.statistics["candidates"][0]["attempts"]
        self.assertTrue(attempts[0]["collides"])
        self.assertEqual(attempts[0]["endpoint"], target.end_points[0].tolist())
        self.assertFalse(attempts[-1]["collides"])
        self.assertEqual(attempts[0]["reason"], "Triangle intersection/contact")
        surround = trimesh.creation.box(extents=(.2, .2, .2))
        blocked = MeshChecker(tool(body.vertices, body.faces), surround.vertices, surround.faces)
        result = filter_targets(target, target.start_points, blocked, goal, p)
        self.assertEqual(result.targets.count, 0)

    def test_search_does_not_apply_additional_endpoint_phi_gate(self):
        target, goal, old_phi = planar_target()
        target.start_points[:, 2] -= .05
        target.end_points[:, 2] -= .05
        # With this fixture's former phi=Z, every alternative endpoint was occupied.
        # Occupancy is not an input to the collision filter: the actual meshes decide.
        self.assertLess(target.end_points[0, 2], 0)
        body = trimesh.creation.box(extents=(.008, .008, .04))
        body.apply_translation([0, 0, .02])
        obstacle = trimesh.creation.box(extents=(.004, .02, .004))
        obstacle.apply_translation([0, 0, -.005])
        checker = MeshChecker(tool(body.vertices, body.faces), obstacle.vertices, obstacle.faces)
        p = Parameters(deposit_mode="dot", collision_clearance_mm=.5, clamp_to_cone=True, cone_deg=30)
        self.assertTrue(checker.endpoint_collides(target, p))
        result = filter_targets(target, target.start_points, checker, goal, p)
        self.assertEqual(result.targets.count, 1)
        self.assertEqual(result.statistics["rotated"], 1)
        self.assertFalse(checker.endpoint_collides(result.targets, p))
        self.assertTrue(all("phi" not in item["reason"].lower()
                            for item in result.statistics["candidates"][0]["attempts"]))

    def test_endpoint_pose_only_for_every_deposit_mode_and_fraction(self):
        target, _, _ = planar_target()
        target.start_z_dirs[0] = [1., 0, 0]
        class Probe:
            endpoint_collides = MeshChecker.endpoint_collides
            def __init__(self):
                self.poses = []
            def collides(self, position, axis, separation):
                self.poses.append((position, axis, separation))
                return False
        for mode in ("line", "dot"):
            for fraction in (0., .25, 1.):
                probe = Probe()
                self.assertFalse(probe.endpoint_collides(target, Parameters(deposit_mode=mode, line_fraction=fraction)))
                self.assertEqual(len(probe.poses), 1)
                position, axis, separation = probe.poses[0]
                np.testing.assert_array_equal(position, target.end_points[0])
                np.testing.assert_array_equal(axis, target.end_z_dirs[0])
                self.assertEqual(separation, 2.)

    def test_start_and_intermediate_collisions_do_not_reject_clear_endpoint(self):
        target, _, _ = planar_target()
        body = trimesh.creation.box(extents=(.001, .001, .001))
        obstacle = trimesh.creation.box(extents=(.001, .001, .001))
        for z in (0., .017):
            shifted = obstacle.copy()
            shifted.apply_translation([0, 0, z])
            checker = MeshChecker(tool(body.vertices, body.faces), shifted.vertices, shifted.faces)
            self.assertTrue(checker.collides([0, 0, z], [0, 0, 1], 0))
            self.assertFalse(checker.endpoint_collides(target, Parameters(line_fraction=1, collision_clearance_mm=0)))

    def test_old_path_sampling_preference_is_ignored(self):
        from workbench.preferences import options_from_dict
        p = options_from_dict(Parameters, dict(collision_enabled=True, collision_path_step_mm=2., collision_goal_tolerance_mm=.1))
        self.assertTrue(p.collision_enabled)
        self.assertFalse(hasattr(p, "collision_path_step_mm"))
        self.assertFalse(hasattr(p, "collision_goal_tolerance_mm"))

    def test_registered_translation_and_rotation_match_original_checker(self):
        # A tiny COLLADA fixture also exercises the active scene transform.
        import collada
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache") as folder:
            folder = Path(folder)
            dae = collada.Collada()
            source = collada.source.FloatSource("positions", np.array([[0., 0, 0], [.01, 0, 0], [0, .01, 0]]), ("X", "Y", "Z"))
            geometry = collada.geometry.Geometry(dae, "mesh", "mesh", [source])
            inputs = collada.source.InputList()
            inputs.addInput(0, "VERTEX", "#positions")
            geometry.primitives.append(geometry.createTriangleSet(np.array([0, 1, 2]), inputs, None))
            dae.geometries.append(geometry)
            scene = collada.scene.Scene("scene", [collada.scene.Node("node", children=[collada.scene.GeometryNode(geometry)],
                transforms=[collada.scene.TranslateTransform(.01, 0, 0)])])
            dae.scenes.append(scene)
            dae.scene = scene
            mesh = folder / "tool.dae"
            with mesh.open("wb") as stream:
                dae.write(stream)
            xacro = folder / "workcell.xacro"
            def write(x, rpy="0 0 0"):
                xacro.write_text(f'''<robot><link name="clay_extruder"><collision><geometry><mesh filename="unused"/></geometry></collision></link>
                <joint name="attachment" type="fixed"><parent link="tool0"/><child link="clay_extruder"/><origin xyz="1 2 3" rpy="0 0 0"/></joint>
                <joint name="tool0_to_extruder_tcp" type="fixed"><parent link="tool0"/><child link="extruder_tcp"/><origin xyz="{x} 0 0" rpy="{rpy}"/></joint></robot>''')
            write(.00423)
            first = ToolGeometry.load(xacro, mesh)
            np.testing.assert_allclose(first.vertices[0], [.01, 0, 0])
            from lib_scalar.extruder_collision import TOOL0_TCP_XYZ, TOOL0_TCP_RPY, transform_from_xyz_rpy, rotation_from_z_axis
            registered = transform_from_xyz_rpy(TOOL0_TCP_XYZ, TOOL0_TCP_RPY)
            np.testing.assert_array_equal(first.target_from_model, np.linalg.inv(registered))
            self.assertGreater(np.linalg.norm(first.target_from_model[:3, 3]), .4)
            write(.02)
            second = ToolGeometry.load(xacro, mesh)
            np.testing.assert_array_equal(first.target_from_model, second.target_from_model)
            self.assertNotEqual(first.metadata["xacro_sha256"], second.metadata["xacro_sha256"])
            write(.5, "1.5 0 0")
            rotated = ToolGeometry.load(xacro, mesh)
            np.testing.assert_array_equal(rotated.target_from_model, first.target_from_model)
            for axis in ([0, 0, 1], [.2, .3, .9]):
                endpoint = [.1, -.2, .3]
                world_tcp = np.eye(4)
                world_tcp[:3, :3] = rotation_from_z_axis(axis)
                world_tcp[:3, 3] = endpoint
                np.testing.assert_allclose(rotated.world_transform(endpoint, axis), world_tcp @ np.linalg.inv(registered))
                np.testing.assert_allclose((rotated.world_transform(endpoint, axis) @ np.r_[TOOL0_TCP_XYZ, 1])[:3], endpoint)
            self.assertTrue(rotated.metadata["tcp_translation_applied"])
            self.assertFalse(rotated.metadata["xacro_tcp_applied"])
            xacro.write_text("<robot/>")
            with self.assertRaises(ValueError):
                ToolGeometry.load(xacro, mesh)

    def test_actual_session_cache_calibration_and_portable_state(self):
        # The local development mirror is not a ROS installation.
        xacro = ROOT.parent / "j1_build_publish/src/custom_workcell/ur20_workcell/urdf/workcell_macro.xacro"
        if not xacro.is_file():
            try:
                xacro = resolve_xacro(ROOT)
            except FileNotFoundError:
                self.skipTest("Workcell repository assets are not installed")
        tool_data = ToolGeometry.load(xacro)
        import xml.etree.ElementTree as ET
        tcp = ET.parse(xacro).find(".//joint[@name='tool0_to_extruder_tcp']/origin")
        from lib_scalar.extruder_collision import TOOL0_TCP_XYZ, TOOL0_TCP_RPY, transform_from_xyz_rpy
        np.testing.assert_allclose(np.asarray(tool_data.metadata["source_robot_tcp"])[:3, 3], [float(x) for x in tcp.get("xyz").split()])
        np.testing.assert_array_equal(tool_data.target_from_model, np.linalg.inv(transform_from_xyz_rpy(TOOL0_TCP_XYZ, TOOL0_TCP_RPY)))
        self.assertEqual(tool_data.metadata["anchor"], "registered_checker_tcp")
        self.assertGreater(len(tool_data.faces), 0)
        inputs = InputOptions()
        with tempfile.TemporaryDirectory(dir=APP / "workbench/.cache") as folder:
            options = dict(data_root=ROOT, output_root=Path(folder),
                           field_path=ROOT / inputs.field_state, original_path=ROOT / inputs.original_field_state,
                           scan_path=ROOT / inputs.scan_mesh, scan_scale=inputs.scan_scale, scan_yaw=inputs.scan_yaw)
            session = Session(**options)
            p = Parameters(count=3, collision_enabled=True, collision_xacro_path=str(xacro), collision_max_angle_deg=10)
            baseline = session.prepare(replace(p, collision_enabled=False))
            preview = session.prepare(p)
            self.assertEqual(preview.rules["collision"]["checked"], baseline.targets.count)
            checker = session.collision_checker
            again = session.prepare(p)
            self.assertIs(checker, session.collision_checker)
            np.testing.assert_array_equal(preview.targets.end_points, again.targets.end_points)
            for i in range(preview.targets.count):
                from workbench.collision import subset
                self.assertFalse(checker.endpoint_collides(subset(preview.targets, [i]), p))
            self.assertEqual(preview.input_metadata["collision"]["evaluation"], "endpoint")
            self.assertIs(preview.collision_debug["tool"], checker.tool)
            self.assertEqual(len(preview.collision_debug["candidates"]), baseline.targets.count)
            view = dict(display=DisplayOptions().__dict__, camera=dict(position=[1, 1, 1], focal_point=[0, 0, 0], up=[0, 0, 1],
                parallel_scale=1, parallel_projection=True, view_angle=30))
            destination = Path(folder) / "saved.b3dstate"
            save_state(session, destination, p, view)
            restored, restored_p, _ = load_state(destination, options)
            self.assertTrue(Path(restored_p.collision_xacro_path).is_file())
            self.assertTrue(Path(restored_p.collision_mesh_path).is_file())
            resumed = restored.prepare(restored_p)
            np.testing.assert_array_equal(preview.targets.end_points, resumed.targets.end_points)
            # Disabled means no geometry load or filter invocation at all.
            with patch.object(session.pipeline, "_check_collisions", side_effect=AssertionError("disabled")):
                session.prepare(replace(p, collision_enabled=False))


if __name__ == "__main__":
    unittest.main()
