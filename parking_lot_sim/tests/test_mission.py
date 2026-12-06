"""Mission decisions around bay confirmation and committed parking, using ROS-shaped stubs."""

import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from node_stubs import load_node_class
from parking_system.common.geometry import Point
from parking_system.common.vehicle import Footprint
from parking_system.wp2_space_assessment.assessment import behind_observed_bay_mouth
from parking_system.wp2_space_assessment.bay_assessor import BayAssessor
from parking_system.wp3_manoeuvre.planner import ManoeuvrePlanner
from parking_system.wp6_control.safety import MotionHistory
from parking_system.wp6_control.state_machine import Action, ParkingHold, State, Supervisor, TRANSIENT_STOP_REASONS


def load_mission():
    mission = load_node_class("integration/mission.py", "ParkingMission")
    mission.drive.__globals__.update(
        Action=Action, behind_observed_bay_mouth=behind_observed_bay_mouth,
        TRANSIENT_STOP_REASONS=TRANSIENT_STOP_REASONS)
    return mission


class MissionTests(unittest.TestCase):


    def test_exploration_rejects_a_bay_with_recent_motion_in_its_entrance(self):
        mission = load_mission()
        confirm = mission.confirm_exploration_bay
        bay = Point(1, 2, 0, 0)
        moving_point = np.array([[bay.x+1.8, bay.y]])
        events, margins, logged = [], [], []
        grid = SimpleNamespace(resolution=0.12, at=lambda point: -8)
        node = SimpleNamespace(
            using_particle_pose=True, survey_trace=[], snapshot=lambda _: grid,
            world=SimpleNamespace(localization_quality=(0.6, 0.34)),
            scan_stamps={"main": 2.1, "front": 2.1, "rear": 2.1},
            settings={"bay_confirm_s": 2.0, "parking_clearance_m": 0.1,
                      "adaptive_parking_max_extra_m": 0.06, "exploration_motion_memory_s": 14.0},
            footprint=SimpleNamespace(front=0.6, bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            publish=lambda: None, transition=lambda *args: None,
            event=lambda name, **values: logged.append((name, values)),
            reject_exploration_bay=lambda point, reason: events.append((point, reason)))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = bay
        node.bays.begin_confirmation(bay)
        node.bays.pending_stop_stamp = 2.0
        node.motion = MotionHistory(node.footprint, 14.0)
        node.motion.history.extend((stamp, moving_point) for stamp in (3.0, 3.2, 3.4))
        node.path_crosses_motion = lambda legs, now: mission.path_crosses_motion(node, legs, now)
        with patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose",
                   side_effect=lambda grid, goal, body, margin, trace: margins.append(margin) or goal):
            confirm(node, bay, 0.0, 3.9)
            self.assertIs(node.bays.pending_bay, bay)
            confirm(node, bay, 0.0, 4.1)
        self.assertIsNone(node.bays.pending_bay)
        self.assertEqual(len(margins), 1)
        self.assertAlmostEqual(margins[0], 0.16)
        self.assertAlmostEqual(node.bays.parking_margin, 0.16)
        self.assertEqual(logged[0][0], "adaptive_parking_clearance")
        self.assertEqual(logged[0][1]["goal"], [bay.x, bay.y, bay.yaw])
        self.assertEqual(logged[0][1]["base_margin_m"], 0.1)
        self.assertAlmostEqual(logged[0][1]["margin_m"], 0.16)
        self.assertEqual((logged[0][1]["boundary_coverage"], logged[0][1]["cluster_mass"],
                          logged[0][1]["scan_match"]), (1.0, 0.6, 0.34))
        self.assertEqual(events, [(bay, "moving_obstacle_in_mouth")])

    def test_exploration_without_extra_clearance_confirms_with_the_base_margin(self):
        mission = load_mission()
        bay = Point(1, 2, 0, 0)
        margins, logged = [], []
        grid = SimpleNamespace(resolution=0.12, at=lambda point: 0)
        node = SimpleNamespace(
            using_particle_pose=True, survey_trace=[], snapshot=lambda _: grid,
            world=SimpleNamespace(localization_quality=(0.0, 0.0)),
            scan_stamps={"front": 2.1}, settings={"parking_clearance_m": 0.1, "adaptive_parking_max_extra_m": 0.0},
            footprint=SimpleNamespace(front=0.6, bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            publish=lambda: None, transition=lambda *args: None,
            event=lambda name, **values: logged.append((name, values)),
            reject_exploration_bay=lambda point, reason: None,
            wall_aligned_target=lambda target, grid: None, request_plan=lambda *args, **kwargs: None,
            navigation_alignment=(0, 0, 0),
            path_crosses_motion=lambda legs, now: False)
        node.planner = SimpleNamespace(staging=None, choose_parking_entry=lambda *args, **kwargs: margins.append(kwargs["margin"]))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = bay
        node.bays.begin_confirmation(bay)
        node.bays.pending_stop_stamp = 2.0
        with patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose",
                   side_effect=lambda grid, goal, body, margin, trace: margins.append(margin) or goal):
            mission.confirm_exploration_bay(node, bay, 0.0, 4.1)
        self.assertEqual(margins, [0.1, 0.1])
        self.assertEqual(node.bays.parking_margin, 0.1)
        self.assertEqual(logged[0][1]["margin_m"], 0.1)
        self.assertEqual(logged[0][1]["boundary_coverage"], 0.0)

    def test_exploration_reuses_its_bay_scoring_when_verifying_standstill(self):
        validate = load_mission().validate_park
        checks, finished = [], []
        bay = Point(1, 2, 0, 0)
        grid = SimpleNamespace(area=lambda *args: (False, 1.0))
        node = SimpleNamespace(
            exploration=True, target=bay, joints=None, snapshot=lambda _: grid,
            settings={"parking_clearance_m": 0.1, "final_position_m": 0.32,
                      "final_yaw_deg": 10, "standstill_s": 1.5},
            footprint=SimpleNamespace(bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            survey_trace=[],
            finish=lambda state, reason, **kwargs: finished.append(state))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = bay
        node.bays.parking_margin = 0.16
        node.supervisor = Supervisor(node.footprint, node.settings)
        areas = []
        grid.area = lambda pose, bounds: areas.append(bounds) or (False, 1.0)
        node.footprint.bounds = lambda margin, **kwargs: (-0.25, 0.6, 0.4+margin)
        with patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose",
                   side_effect=lambda *args: checks.append(args) or bay):
            validate(node, bay, 0.0, 3.0)
            self.assertEqual(finished, [])
            validate(node, bay, 0.0, 4.6)
        self.assertEqual(checks, [(grid, bay, node.footprint, 0.16, node.survey_trace)]*2)
        self.assertEqual(areas, [(-0.25, 0.6, 0.56)]*2)
        self.assertEqual(finished, ["parked"])

    def scenario_park_node(self, grid):
        finished, replans = [], []
        target = Point(1, 2, 0, 0)
        node = SimpleNamespace(
            exploration=False, target=target, joints=None, snapshot=lambda _: grid,
            settings={"parking_clearance_m": 0.1, "final_position_m": 0.32,
                      "final_yaw_deg": 10, "standstill_s": 1.5},
            footprint=SimpleNamespace(bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            survey_trace=[],
            replan=lambda pose, now, reason: replans.append(reason),
            finish=lambda state, reason, **kwargs: finished.append(state))
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.supervisor = Supervisor(node.footprint, node.settings)
        return node, target, finished, replans

    def test_scenario_park_is_not_rescored_as_a_bay_from_inside(self):
        # Odometry drift during the reverse entry smears the neighbours into ghost
        # flanks, so slot_score fails from inside the bay although the park is fine.
        validate = load_mission().validate_park
        node, target, finished, replans = self.scenario_park_node(
            SimpleNamespace(area=lambda *args: (False, 1.0)))
        pose = Point(target.x, target.y+0.25, 0, 0)
        with patch("parking_system.wp2_space_assessment.bay_assessor.slot_score", return_value=None):
            validate(node, pose, 0.0, 3.0)
            validate(node, pose, 0.0, 4.6)
        self.assertEqual(replans, [])
        self.assertEqual(finished, ["parked"])

    def test_scenario_park_with_obstacle_in_target_replans(self):
        validate = load_mission().validate_park
        node, target, finished, replans = self.scenario_park_node(
            SimpleNamespace(area=lambda *args: (True, 1.0)))
        validate(node, target, 0.0, 3.0)
        self.assertEqual(replans, ["target_no_longer_qualifies_as_parking_bay"])
        self.assertEqual(finished, [])

    def test_map_frame_expresses_odom_poses_through_the_slam_alignment(self):
        mission = load_mission()
        events = []
        node = SimpleNamespace(mission_frame="map", frame_alignment=None,
                               event=lambda name, **fields: events.append((name, fields)))
        odom = Point(2.0, 0.0, 0.0, 0.0)
        self.assertIsNone(mission.in_mission_frame(node, odom))      # no SLAM alignment yet
        # Scan insertion fetches the alignment itself: tick() waits for fresh scans first.
        startup = SimpleNamespace(mission_frame="map", frame_alignment=None, odom=None,
                                  map_alignment=lambda: (1.0, 0.0, 0.0))
        startup.update_frame_alignment = lambda pose, alignment: mission.update_frame_alignment(
            startup, pose, alignment)
        mission.refresh_frame_alignment(startup)
        self.assertEqual(startup.frame_alignment, (1.0, 0.0, 0.0))
        mission.update_frame_alignment(node, odom, (0.0, 0.0, math.pi/2))
        pose = mission.in_mission_frame(node, odom)
        self.assertAlmostEqual(pose.x, 0.0)
        self.assertAlmostEqual(pose.y, 2.0)
        mission.update_frame_alignment(node, odom, (0.02, 0.0, math.pi/2))
        self.assertEqual(events, [])                                 # small corrections are not logged
        mission.update_frame_alignment(node, odom, (0.30, 0.0, math.pi/2))
        self.assertEqual(events[0][0], "map_frame_correction")
        self.assertAlmostEqual(events[0][1]["shift_m"], 0.28)

    def test_navigation_frame_and_target_record_follow_the_mission_frame(self):
        mission = load_mission()
        cases = (("odom", False, "map"), ("odom", True, "odom"), ("map", False, "map"), ("map", True, "map"))
        for frame, exploration, expected in cases:
            with self.subTest(frame=frame, exploration=exploration):
                node = SimpleNamespace(mission_frame=frame, exploration=exploration)
                self.assertEqual(mission.navigation_frame(node), expected)
        target = Point(1, 2, 0.5, 0)
        namespace = mission.navigation_frame.__globals__
        self.assertEqual(namespace["target_record"]({}, target), {"target_odom": [1, 2, 0.5]})
        self.assertEqual(namespace["target_record"]({"mission_frame": "map"}, target), {"target_map": [1, 2, 0.5]})
        with self.assertRaises(ValueError):
            namespace["mission_frame"]({"mission_frame": "world"})

    def test_committed_reverse_tracking_error_stops_before_rechecking(self):
        mission = load_mission()
        changes, commands = [], []
        pose = Point(1, 2, 0, 0)
        supervisor = Supervisor(None, {})
        supervisor.parking_locked = True
        supervisor.state = State.EXECUTING_PARKING
        supervisor.follower = SimpleNamespace(legs=[(-1, [pose])])
        node = SimpleNamespace(
            exploration=True, kind="parking", supervisor=supervisor, planner=ManoeuvrePlanner(None, {}),
            publish=lambda: commands.append((0.0, 0.0)), event=lambda *args, **kwargs: None,
            transition=lambda phase, detail: changes.append(phase))
        mission.replan(node, pose, 5.0, "tracking_error")
        self.assertEqual(commands, [(0.0, 0.0)])
        self.assertEqual(changes, ["holding_parking"])
        self.assertEqual(supervisor.parking_hold, ParkingHold(5.0, "tracking_error", True))
        self.assertFalse(node.planner.retreat_requested)

    def test_stopped_vehicle_inside_bay_is_verified_or_held_without_a_new_path(self):
        mission = load_mission()
        check = mission.recheck_committed_parking
        target = Point(1, 2, 0, 0)
        footprint = Footprint(-0.55, 2.45, 1.28, 1.06)
        for lateral_error, expected in ((0.18, "verifying_park"), (0.52, "tracking_error")):
            with self.subTest(lateral_error=lateral_error):
                decisions = []
                node = SimpleNamespace(
                    scan_stamps={"front": 5.2, "rear": 5.1},
                    using_particle_pose=True, snapshot=lambda _: object(),
                    settings={"parking_clearance_m": 0.1, "final_position_m": 0.32},
                    footprint=footprint, target=target,
                    transition=lambda phase, detail: decisions.append(phase),
                    finish_parking_hold=decisions.append)
                node.bays = BayAssessor(footprint, 0.1, 2.0)
                node.bays.exploration_bay = target
                node.supervisor = Supervisor(footprint, node.settings)
                node.supervisor.parking_hold = ParkingHold(5.0, "tracking_error", True)
                pose = Point(1, 2+lateral_error, 0, 0)
                check(node, pose, 0.07, 5.3)
                self.assertEqual(decisions, [])
                check(node, pose, 0.0, 5.4)
                self.assertEqual(decisions, [expected])

    @patch("parking_system.wp2_space_assessment.bay_assessor.observed_parking_pose", return_value=True)
    def test_incomplete_insertion_retries_only_the_same_bay_in_reverse(self, _):
        mission = load_mission()
        check = mission.recheck_committed_parking
        target = Point(1, 2, 0, 0)
        pose = Point(3, 2, 0, 0)
        grid, planned = object(), []
        node = SimpleNamespace(
            scan_stamps={"front": 5.2, "rear": 5.1},
            using_particle_pose=True, snapshot=lambda _: grid, settings={"parking_clearance_m": 0.1},
            footprint=Footprint(-0.55, 2.45, 1.28, 1.06), target=target, survey_trace=[],
            event=lambda *args, **kwargs: None,
            start_parking_reverse=lambda start, current, now: planned.append((start, current, now)) or True)
        node.bays = BayAssessor(node.footprint, 0.1, 2.0)
        node.bays.exploration_bay = target
        node.supervisor = Supervisor(node.footprint, node.settings)
        node.supervisor.parking_hold = ParkingHold(5.0, "tracking_error", True)
        check(node, pose, 0.0, 5.4)
        self.assertTrue(node.supervisor.parking_retry_used)
        self.assertEqual(planned, [(pose, grid, 5.4)])

    def test_survey_replan_does_not_blacklist_goal_on_transient_commanded_stop(self):
        mission = load_mission()
        target = Point(6, 0, 0, 0)
        pose = Point(1, 0, 0, 0)
        supervisor = Supervisor(None, {})
        supervisor.state = State.EXECUTING_SURVEY
        supervisor.follower = SimpleNamespace(legs=[(1, [pose, target])])
        node = SimpleNamespace(
            exploration=True, kind="survey", target=target, supervisor=supervisor,
            planner=ManoeuvrePlanner(None, {}),
            publish=lambda: None, event=lambda *args, **kwargs: None, transition=lambda *args: None)
        mission.replan(node, pose, 12.0, "commanded_stop")
        self.assertEqual(node.planner.survey_blockages, [])
        mission.replan(node, pose, 15.0, "no_progress")
        self.assertEqual(node.planner.survey_blockages, [(target, None, 15.0)])


if __name__ == "__main__":
    unittest.main()
