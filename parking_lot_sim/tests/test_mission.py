"""Mission decisions around bay confirmation and committed parking, using ROS-shaped stubs."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from node_stubs import load_node_class
from parking_system.common.geometry import distance, in_box, Point
from parking_system.common.vehicle import Footprint
from parking_system.wp2_space_assessment.assessment import behind_observed_bay_mouth
from parking_system.wp2_space_assessment.bay_assessor import BayAssessor
from parking_system.wp3_manoeuvre.planner import ManoeuvrePlanner


class MissionTests(unittest.TestCase):


    @patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose",
           side_effect=lambda grid, bay, *args: bay)
    def test_exploration_rejects_a_bay_with_recent_motion_in_its_entrance(self, _):
        mission = load_node_class("integration/mission.py", "ParkingMission")
        confirm = mission.confirm_exploration_bay
        confirm.__globals__["in_box"] = in_box
        confirm.__globals__["distance"] = distance
        bay = Point(1, 2, 0, 0)
        moving_point = np.array([[bay.x+1.8, bay.y]])
        events = []
        node = SimpleNamespace(
            using_particle_pose=True, survey_trace=[], snapshot=lambda _: object(),
            scan_stamps={"main": 2.1, "front": 2.1, "rear": 2.1},
            settings={"bay_confirm_s": 2.0, "parking_clearance_m": 0.1,
                      "exploration_motion_memory_s": 14.0},
            footprint=SimpleNamespace(front=0.6, bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            motion_history=[(3.0, moving_point), (3.2, moving_point), (3.4, moving_point)],
            publish=lambda: None, event=lambda *args, **kwargs: None, transition=lambda *args: None,
            reject_exploration_bay=lambda point, reason: events.append((point, reason)))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = bay
        node.bays.begin_confirmation(bay)
        node.bays.pending_stop_stamp = 2.0
        node.path_crosses_motion = lambda legs, now: mission.path_crosses_motion(node, legs, now)
        confirm(node, bay, 0.0, 3.9)
        self.assertIs(node.bays.pending_bay, bay)
        confirm(node, bay, 0.0, 4.1)
        self.assertIsNone(node.bays.pending_bay)
        self.assertEqual(events, [(bay, "moving_obstacle_in_mouth")])

    def test_exploration_reuses_its_bay_scoring_when_verifying_standstill(self):
        validate = load_node_class("integration/mission.py", "ParkingMission").validate_park
        checks, finished = [], []
        validate.__globals__["distance"] = distance
        bay = Point(1, 2, 0, 0)
        grid = SimpleNamespace(area=lambda *args: (False, 1.0))
        node = SimpleNamespace(
            exploration=True, target=bay, joints=None, snapshot=lambda _: grid,
            settings={"parking_clearance_m": 0.1, "final_position_m": 0.32,
                      "final_yaw_deg": 10, "standstill_s": 1.5},
            footprint=SimpleNamespace(bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            survey_trace=[], park_anchor=None, stopped_since=None, active_station=None,
            finish=lambda state, reason, **kwargs: finished.append(state))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = bay
        with patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose",
                   side_effect=lambda *args: checks.append(args) or bay):
            validate(node, bay, 0.0, 3.0)
            self.assertEqual(finished, [])
            validate(node, bay, 0.0, 4.6)
        self.assertEqual(checks, [(grid, bay, node.footprint, 0.1, node.survey_trace)]*2)
        self.assertEqual(finished, ["parked"])

    def test_committed_reverse_tracking_error_stops_before_rechecking(self):
        mission = load_node_class("integration/mission.py", "ParkingMission")
        changes, commands = [], []
        pose = Point(1, 2, 0, 0)
        node = SimpleNamespace(
            exploration=True, parking_locked=True, kind="parking", phase="executing_parking",
            follower=SimpleNamespace(legs=[(-1, [pose])]), planner=ManoeuvrePlanner(None, {}),
            publish=lambda: commands.append((0.0, 0.0)), event=lambda *args, **kwargs: None,
            transition=lambda phase, detail: changes.append(phase))
        mission.replan(node, pose, 5.0, "tracking_error")
        self.assertEqual(commands, [(0.0, 0.0)])
        self.assertEqual(changes, ["holding_parking"])
        self.assertEqual(node.parking_hold, (5.0, "tracking_error", True))
        self.assertFalse(node.planner.retreat_requested)

    def test_stopped_vehicle_inside_bay_is_verified_or_held_without_a_new_path(self):
        mission = load_node_class("integration/mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        check.__globals__.update(distance=distance, behind_observed_bay_mouth=behind_observed_bay_mouth)
        target = Point(1, 2, 0, 0)
        footprint = Footprint(-0.55, 2.45, 1.28, 1.06)
        for lateral_error, expected in ((0.18, "verifying_park"), (0.52, "tracking_error")):
            with self.subTest(lateral_error=lateral_error):
                decisions = []
                node = SimpleNamespace(
                    parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
                    using_particle_pose=True, snapshot=lambda _: object(),
                    settings={"parking_clearance_m": 0.1, "final_position_m": 0.32},
                    footprint=footprint, target=target,
                    transition=lambda phase, detail: decisions.append(phase),
                    finish_parking_hold=decisions.append)
                node.bays = BayAssessor(footprint, 0.1, 2.0)
                node.bays.exploration_bay = target
                pose = Point(1, 2+lateral_error, 0, 0)
                check(node, pose, 0.07, 5.3)
                self.assertEqual(decisions, [])
                check(node, pose, 0.0, 5.4)
                self.assertEqual(decisions, [expected])

    @patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose", return_value=True)
    def test_incomplete_insertion_retries_only_the_same_bay_in_reverse(self, _):
        mission = load_node_class("integration/mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        target = Point(1, 2, 0, 0)
        pose = Point(3, 2, 0, 0)
        check.__globals__["behind_observed_bay_mouth"] = behind_observed_bay_mouth
        grid, planned = object(), []
        node = SimpleNamespace(
            parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
            using_particle_pose=True, snapshot=lambda _: grid, settings={"parking_clearance_m": 0.1},
            footprint=Footprint(-0.55, 2.45, 1.28, 1.06), target=target, survey_trace=[],
            parking_retry_used=False,
            event=lambda *args, **kwargs: None,
            start_parking_reverse=lambda start, current, now: planned.append((start, current, now)) or True)
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = target
        check(node, pose, 0.0, 5.4)
        self.assertTrue(node.parking_retry_used)
        self.assertEqual(planned, [(pose, grid, 5.4)])

    def test_survey_replan_does_not_blacklist_goal_on_transient_commanded_stop(self):
        mission = load_node_class("integration/mission.py", "ParkingMission")
        target = Point(6, 0, 0, 0)
        pose = Point(1, 0, 0, 0)
        node = SimpleNamespace(
            exploration=True, kind="survey", phase="executing_survey", target=target,
            follower=SimpleNamespace(legs=[(1, [pose, target])]),
            planner=ManoeuvrePlanner(None, {}),
            TRANSIENT_STOP_REASONS=mission.TRANSIENT_STOP_REASONS,
            publish=lambda: None, event=lambda *args, **kwargs: None, transition=lambda *args: None)
        mission.replan(node, pose, 12.0, "commanded_stop")
        self.assertEqual(node.planner.survey_blockages, [])
        mission.replan(node, pose, 15.0, "no_progress")
        self.assertEqual(node.planner.survey_blockages, [(target, None, 15.0)])


if __name__ == "__main__":
    unittest.main()
