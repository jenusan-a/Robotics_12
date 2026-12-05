import unittest
from unittest.mock import patch

from parking_system.common.geometry import Point
from parking_system.common.vehicle import Footprint
from parking_system.wp2_space_assessment import bay_assessor


class BayAssessorTests(unittest.TestCase):
    def setUp(self):
        self.bays = bay_assessor.BayAssessor(Footprint(-0.55, 2.45, 1.28, 1.06), 0.1, 2.0)
        self.pose = Point(0, 0, 0, 0)
        self.bay = Point(4, 0, 0, 0)
        self.grid = object()

    def test_exploration_remembers_a_discovery_before_localization_and_skips_rejections(self):
        with patch.object(bay_assessor, "observed_row_bays", return_value=[self.bay]) as discover, \
                patch.object(bay_assessor, "observed_parking_pose", return_value=self.bay) as confirm:
            first = self.bays.inspect_exploration(self.grid, self.pose, 10.0, True, 0.0, False, [])
            self.assertEqual(first.observed, (self.bay,))
            self.assertIsNone(first.target)
            confirm.assert_not_called()

            early = self.bays.inspect_exploration(self.grid, self.pose, 11.0, True, 0.0, True, [])
            self.assertIsNone(early.target)
            self.assertEqual(discover.call_count, 1)

            localized = self.bays.inspect_exploration(self.grid, self.pose, 12.0, True, 0.0, True, [])
            self.assertEqual(localized.observed, ())
            self.assertIs(localized.target, self.bay)
            self.assertIs(self.bays.exploration_bay, self.bay)

            self.bays.reject(self.bay)
            rejected = self.bays.inspect_exploration(self.grid, self.pose, 14.0, True, 0.0, True, [])
            self.assertIsNone(rejected.target)
            self.assertEqual(confirm.call_count, 1)

    def test_confirmation_waits_for_stop_fresh_scans_and_localization(self):
        self.bays.begin_confirmation(self.bay)
        self.assertFalse(self.bays.ready_to_confirm(0.04, 1.0, {"front": 1.0}, True))
        self.assertIsNone(self.bays.pending_stop_stamp)
        self.assertFalse(self.bays.ready_to_confirm(0.0, 2.0, {"front": 2.0}, True))
        self.assertFalse(self.bays.ready_to_confirm(0.0, 4.0, {"front": 2.0}, True))
        self.assertTrue(self.bays.ready_to_confirm(0.0, 4.0, {"front": 2.1}, True))
        self.assertFalse(self.bays.ready_to_confirm(0.0, 8.99, {"front": 2.1}, False))
        self.assertTrue(self.bays.ready_to_confirm(0.0, 9.0, {"front": 2.1}, False))

    def test_scenario_candidates_fall_back_to_recently_verified_memory(self):
        with patch.object(bay_assessor, "candidate_poses", side_effect=[[self.bay], [], []]), \
                patch.object(bay_assessor, "slot_score", return_value=0.0) as score:
            first = self.bays.scenario_candidates(self.grid, self.pose, [], 0.0, 0.0, True, [])
            second = self.bays.scenario_candidates(self.grid, self.pose, [], 0.0, 0.0, True, [])
            rejected = self.bays.scenario_candidates(self.grid, self.pose, [self.bay], 0.0, 0.0, True, [])
        self.assertEqual(first, [self.bay])
        self.assertEqual(second, [self.bay])
        self.assertEqual(rejected, [])
        score.assert_called_once_with(self.grid, self.bay, self.bays.footprint, 0.1, [])
