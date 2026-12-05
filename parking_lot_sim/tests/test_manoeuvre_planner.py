"""ROS-free parking and survey planning decisions."""

from types import SimpleNamespace
import unittest

from parking_system.common.geometry import Point
from parking_system.common.vehicle import Footprint
from parking_system.wp3_manoeuvre.planner import ManoeuvrePlanner


class ManoeuvrePlannerTests(unittest.TestCase):
    def setUp(self):
        self.planner = ManoeuvrePlanner(Footprint(-0.2, 0.6, 0.4, 0.35), {
            "parking_clearance_m": 0.10,
            "exploration_survey_margin_m": 0.20,
            "planning_radius_m": 1.0,
        })
        self.grid = SimpleNamespace(area=lambda *_: (False, 1.0))

    def test_scenario_fallback_forms_a_clear_forward_approach_and_reverse_insertion(self):
        start, target = Point(0, 0, 0, 0), Point(2, 0, 0, 0)
        staging = self.planner.staged_parking_fallback(target, self.grid, "occupied_sweep", staged=False)
        self.assertAlmostEqual(staging.x, 3.30)
        self.assertIsNone(self.planner.staged_parking_fallback(target, self.grid, "occupied_sweep", staged=True))

        route = self.planner.check_path(
            [start, staging], start, staging, target, kind="parking", staged=True, exploration=False,
            using_particle_pose=False, route_started=True, snapshot=lambda: self.grid,
            crosses_motion=lambda _: self.fail("Scenario paths use only static clearance"))
        self.assertIsNone(route.reason)
        self.assertEqual([direction for direction, _ in route.legs], [1, -1])
        self.assertEqual(route.points[-1], target)

    def test_survey_reports_first_unobserved_ground_before_checking_motion(self):
        points = [Point(x, 0, 0, 0) for x in (0, 0.5, 1, 1.5, 2)]
        self.grid.has_ground_observation = lambda point: point.x < 1.0
        route = self.planner.check_path(
            points, points[0], points[-1], points[-1], kind="survey", staged=False, exploration=True,
            using_particle_pose=False, route_started=True, snapshot=lambda: self.grid,
            crosses_motion=lambda _: self.fail("An unobserved path already failed its ground check"))
        self.assertEqual(route.reason, "unobserved_ground")
        self.assertEqual(route.conflict, points[2])
        self.assertIsNotNone(route.legs)

    def test_exploration_expires_blockages_and_retries_near_a_real_sweep_conflict(self):
        start, target = Point(0, 0, 0, 0), Point(4, 0, 0, 0)
        conflict, old = Point(0.3, 0, 0, 0), Point(5, 0, 0, 0)
        self.planner.survey_blockages = [(old, None, 1.0), (old, conflict, 1.0)]

        self.planner.record_survey_plan_failure(
            target, 17.0, exploration=True, reason="commanded_stop", start=start, transient=True)
        self.assertEqual(self.planner.survey_blockages, [(old, conflict, 1.0)])
        self.assertFalse(self.planner.take_retreat_request())

        self.planner.record_survey_plan_failure(
            target, 37.0, exploration=True, reason="occupied_sweep", start=start, conflict=conflict)
        self.assertEqual(self.planner.survey_blockages, [(target, conflict, 37.0)])
        self.assertTrue(self.planner.take_retreat_request())
        self.assertFalse(self.planner.take_retreat_request())


if __name__ == "__main__":
    unittest.main()
