"""Converging-front detection and bounded out-of-goal recovery with real FCL."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

import numpy as np
import trimesh

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from workbench.app import paths
paths()
from lib_scalar.collision import GoalAttachment, MeshChecker, filter_targets
from lib_scalar.goal_escape import GoalEscape, escape_message
from lib_scalar.print_targets import OrientedLineTargets
from workbench.config import Parameters
from workbench.tool_geometry import ToolGeometry


class GoalEscapeTests(unittest.TestCase):
    def setUp(self):
        vertices = np.array([[-.1, 0, -.1], [.1, 0, -.1], [.1, 0, .1], [-.1, 0, .1]])
        self.goal = GoalAttachment(vertices, [[0, 1, 2], [0, 2, 3]])
        self.sources = np.array([[-.005, 0, 0], [.005, 0, 0]])
        self.escape = GoalEscape(self.goal, self.sources, [[1., 0, 0], [-1., 0, 0]])
        source = self.sources[:1]
        self.target = OrientedLineTargets(source.copy(), source + [0, 0, .02],
                                          np.array([[0., 0, 1]]), np.array([[0., 0, 1]]))
        self.parameters = Parameters(mode="contour_heat_lift", collision_enabled=True,
            collision_goal_escape_enabled=True, collision_clearance_mm=.5,
            collision_goal_escape_max_offset_mm=6.,
            collision_angle_step_deg=5, collision_max_angle_deg=30, clamp_to_cone=True, cone_deg=30)

    def checker(self):
        body = trimesh.creation.box(extents=(.003, .003, .04))
        body.apply_translation([0, 0, .02])
        obstacle = trimesh.creation.box(extents=(.2, .006, .015))
        obstacle.apply_translation([0, 0, .05])
        tool = ToolGeometry(body.vertices, body.faces, np.eye(4), Path(), Path(), {})
        return MeshChecker(tool, obstacle.vertices, obstacle.faces)

    def test_only_converging_opposition_in_range_triggers(self):
        context = self.escape.opponent(self.sources[0], self.parameters)
        self.assertAlmostEqual(context["opposition_deg"], 180.)
        self.assertAlmostEqual(context["front_distance_mm"], 10.)
        diverging = GoalEscape(self.goal, self.sources, [[-1., 0, 0], [1., 0, 0]])
        parallel = GoalEscape(self.goal, self.sources, [[1., 0, 0], [1., 0, 0]])
        for escape, p in ((diverging, self.parameters), (parallel, self.parameters),
                          (self.escape, replace(self.parameters, collision_goal_escape_radius_mm=5))):
            self.assertIsNone(escape.opponent(self.sources[0], p))

    def test_fcl_rescue_leaves_goal_and_preserves_base(self):
        checker = self.checker()
        original = filter_targets(self.target, self.sources[:1], checker, self.goal, self.parameters)
        self.assertEqual(original.targets.count, 0)
        recovered = filter_targets(self.target, self.sources[:1], checker, self.goal, self.parameters, self.escape)
        self.assertEqual(recovered.targets.count, 1)
        self.assertEqual(recovered.statistics["goal_escape_recovered"], 1)
        axis = recovered.targets.end_z_dirs[0]
        end = recovered.targets.end_points[0]
        np.testing.assert_allclose(end - .02 * axis, self.sources[0], atol=1e-10)
        self.assertGreater(abs(end[1]), 0)
        self.assertLessEqual(abs(end[1]) * 1000, 6.)
        self.assertGreaterEqual(axis[2], np.cos(np.deg2rad(30)) - 1e-10)
        self.assertFalse(checker.endpoint_collides(recovered.targets, self.parameters))
        self.assertIn("1 recovered", escape_message(recovered.statistics))
        self.assertEqual(recovered.statistics["candidates"][0]["attempts"][-1]["search"], "goal_escape")

    def test_cone_offset_and_disabled_search_cannot_be_bypassed(self):
        for p in (replace(self.parameters, cone_deg=0),
                  replace(self.parameters, collision_goal_escape_max_offset_mm=.1),
                  replace(self.parameters, collision_max_angle_deg=0)):
            result = filter_targets(self.target, self.sources[:1], self.checker(), self.goal, p, self.escape)
            self.assertEqual(result.targets.count, 0)
            self.assertEqual(result.statistics["goal_escape_recovered"], 0)
        original = filter_targets(self.target, self.sources[:1], self.checker(), self.goal, self.parameters)
        self.assertEqual(original.statistics["goal_escape_tried"], 0)
        self.assertEqual(escape_message(original.statistics), "")
        disabled = filter_targets(self.target, self.sources[:1], self.checker(), self.goal,
                                  replace(self.parameters, collision_goal_escape_enabled=False), self.escape)
        self.assertEqual(disabled.targets.count, 0)
        self.assertEqual(disabled.statistics["goal_escape_tried"], 0)

    def test_normal_winding_does_not_change_feasibility_and_clear_pose_stays(self):
        self.goal.normals *= -1
        result = filter_targets(self.target, self.sources[:1], self.checker(), self.goal, self.parameters, self.escape)
        self.assertEqual(result.targets.count, 1)
        class Clear:
            pose_checks = 0
            def endpoint_collides(self, target, p):
                self.pose_checks += 1
                return False
        result = filter_targets(self.target, self.sources[:1], Clear(), self.goal, self.parameters, self.escape)
        np.testing.assert_array_equal(result.targets.end_points, self.target.end_points)
        self.assertEqual(result.statistics["goal_escape_tried"], 0)


if __name__ == "__main__":
    unittest.main()
