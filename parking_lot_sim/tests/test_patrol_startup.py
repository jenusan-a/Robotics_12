"""Startup regression using ROS-shaped stubs, without claiming a live ROS test."""

import ast
from collections import deque
import copy
import json
import math
from pathlib import Path
import sys
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
import patrol_route
import map_grid
from parking_core import Footprint, adaptive_parking_clearance, behind_observed_bay_mouth, distance, in_box


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class Twist(Message):
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class ParameterStub:
    def __init__(self, name, value=None, **kwargs):
        self.name, self.value = name, value

    def to_parameter_msg(self):
        return self


class Future:
    def __init__(self, value=None, done=False):
        self.value, self.complete = value, done

    def done(self):
        return self.complete

    def result(self):
        return self.value


class ServiceClient:
    def __init__(self):
        self.ready = False
        self.requests, self.futures = [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        future = Future()
        self.futures.append(future)
        return future


class RosNodeStub:
    """Keep Node.handle protected, as it is in rclpy.Node."""

    @property
    def handle(self):
        return "underlying_ros_node"

    @handle.setter
    def handle(self, value):
        raise AttributeError("handle cannot be modified after node creation")

    def __init__(self, *args, **kwargs):
        self.logs = []
        self.subscriptions = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, error=self.logs.append)

    def create_publisher(self, *args, **kwargs):
        return Publisher()

    def create_subscription(self, *args, **kwargs):
        self.subscriptions.append(args)
        return object()

    def create_timer(self, *args, **kwargs):
        return object()

    def create_client(self, *args, **kwargs):
        return ServiceClient()


def load_node_class(filename, class_name):
    path = ROOT/"scripts"/filename
    tree = ast.parse(path.read_text(encoding="utf-8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    namespace = dict(vars(patrol_route))
    namespace.update(vars(map_grid))
    namespace.update({
        "__file__": str(path), "__name__": "node_startup_regression",
        "Node": RosNodeStub, "Parameter": ParameterStub,
        "Path": Path, "json": json, "math": math, "subprocess": subprocess, "time": time,
        "copy": copy,
        "QoSProfile": lambda **k: object(),
        "DurabilityPolicy": SimpleNamespace(TRANSIENT_LOCAL=1),
        "ReliabilityPolicy": SimpleNamespace(RELIABLE=1),
        "Buffer": lambda: object(), "TransformListener": lambda *a: object(),
        "ActionClient": lambda *a: SimpleNamespace(server_is_ready=lambda: False),
        "NavigateToPose": object, "RosPath": Message, "Bool": Message,
        "String": Message, "Int8": Message, "OccupancyGrid": Message, "Odometry": Message,
        "SetParameters": SimpleNamespace(Request=Message),
        "LaserScan": Message, "Twist": Twist, "qos_profile_sensor_data": object(),
        "GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4),
        "PointCloud2": Message,
        "PointField": type("PointField", (Message,), {"FLOAT32": 7, "UINT32": 6}),
    })
    helpers = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name != "main"]
    exec(compile(ast.Module(body=helpers+[node], type_ignores=[]), str(path), "exec"), namespace)
    return namespace[class_name]


class StartupTests(unittest.TestCase):
    def test_single_pass_searches_on_first_loop_and_keeps_two_lap_baseline(self):
        initialize = load_node_class("parking_mission.py", "ParkingMission").initialize_course
        config = ROOT/"config"
        robot = json.loads((config/"limo.json").read_text())
        course = json.loads((config/"patrol.json").read_text())
        origin = patrol_route.Point(0, 0, 0, 0)
        single = SimpleNamespace(single_pass=True, course=deque(), robot=robot, course_config=course,
                                 event=lambda kind: None)
        baseline = SimpleNamespace(single_pass=False, course=deque(), robot=robot, course_config=course)
        for mission in (single, baseline):
            initialize(mission, origin, (0, 0, 0))
        self.assertEqual([leg[0] for leg in baseline.course][:4],
                         ["mapping_entry", "mapping_loop", "return_home", "inspection_entry"])
        self.assertTrue(all(phase == "single_pass_search" for phase, _, _ in single.course))
        self.assertEqual([inspection[0]["id"] for _, _, inspection in single.course if inspection],
                         [1, 2, 3, 4, 5, 5])
        self.assertEqual(single.course[0][1][0], baseline.course[0][1][0])
        self.assertEqual(single.course[-1][1][-1], baseline.course[1][1][-1])

    def test_live_bay_rechecks_only_after_stopping_and_receiving_new_scans(self):
        confirm = load_node_class("parking_mission.py", "ParkingMission").confirm_live_bay
        point = patrol_route.Point(1, 0, 0, 0)
        plan = [(-1, [point, point])]
        calls = []
        node = SimpleNamespace(
            pending_bay=point, pending_stop_stamp=None, using_particle_pose=True, exploration=False,
            scan_stamps={"main": 1.0, "front": 1.0, "rear": 1.0},
            course=[("single_pass_search", [point]*5, None)], course_start=0,
            follower=SimpleNamespace(index=2), publish=lambda: None, event=lambda *a, **k: None,
            live_bay_plan=lambda *args: (point, plan), follow=lambda *args: calls.append(args))
        confirm(node, point, 0.10, 2.0)
        self.assertIsNone(node.pending_stop_stamp)
        confirm(node, point, 0.0, 2.1)
        node.scan_stamps.update(main=2.2, front=2.2)
        confirm(node, point, 0.0, 2.2)
        self.assertEqual(calls, [])
        node.scan_stamps["rear"] = 2.25
        confirm(node, point, 0.0, 2.3)
        self.assertEqual(calls, [(point, plan[0][1], plan)])
        self.assertIsNone(node.pending_bay)

    def test_exploration_rejects_a_bay_with_recent_motion_in_its_entrance(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        confirm = mission.confirm_exploration_bay
        confirm.__globals__["in_box"] = in_box
        confirm.__globals__["distance"] = distance
        confirm.__globals__["adaptive_parking_clearance"] = adaptive_parking_clearance
        bay = patrol_route.Point(1, 2, 0, 0)
        moving_point = np.array([[bay.x+1.8, bay.y]])
        events, margins = [], []
        confirm.__globals__["observed_parking_pose"] = lambda grid, goal, body, margin, trace: margins.append(margin) or goal
        grid = SimpleNamespace(resolution=0.12, at=lambda point: -8)
        node = SimpleNamespace(
            exploration_bay=bay, pending_bay=bay, pending_stop_stamp=2.0,
            using_particle_pose=True, localization_quality=(0.6, 0.34),
            survey_trace=[], snapshot=lambda _: grid,
            scan_stamps={"main": 2.1, "front": 2.1, "rear": 2.1},
            settings={"single_pass_inspection_s": 2.0, "parking_clearance_m": 0.1,
                      "adaptive_parking_max_extra_m": 0.06,
                      "exploration_motion_memory_s": 14.0},
            footprint=SimpleNamespace(front=0.6, bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            motion_history=[(3.0, moving_point), (3.2, moving_point), (3.4, moving_point)],
            publish=lambda: None, event=lambda *args, **kwargs: None, transition=lambda *args: None,
            reject_exploration_bay=lambda point, reason: events.append((point, reason)))
        node.path_crosses_motion = lambda legs, now: mission.path_crosses_motion(node, legs, now)
        confirm(node, bay, 0.0, 3.9)
        self.assertIs(node.pending_bay, bay)
        confirm(node, bay, 0.0, 4.1)
        self.assertIsNone(node.pending_bay)
        self.assertEqual(len(margins), 1)
        self.assertAlmostEqual(margins[0], 0.16)
        self.assertEqual(events, [(bay, "moving_obstacle_in_mouth")])

    def test_exploration_reuses_its_bay_scoring_when_verifying_standstill(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        validate = mission.validate_park
        checks, finished = [], []
        validate.__globals__["distance"] = distance
        bay = patrol_route.Point(1, 2, 0, 0)
        validate.__globals__["observed_parking_pose"] = lambda *args: checks.append(args) or bay
        grid = SimpleNamespace(area=lambda *args: (False, 1.0))
        node = SimpleNamespace(
            exploration=True, exploration_bay=bay, target=bay, joints=None, snapshot=lambda _: grid,
            exploration_parking_margin=0.16,
            settings={"parking_clearance_m": 0.1, "final_position_m": 0.32,
                      "final_yaw_deg": 10, "standstill_s": 1.5},
            footprint=SimpleNamespace(bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            survey_trace=[], park_anchor=None, stopped_since=None, active_station=None,
            finish=lambda state, reason, **kwargs: finished.append(state))
        node.parking_margin = lambda: mission.parking_margin(node)
        validate(node, bay, 0.0, 3.0)
        self.assertEqual(finished, [])
        validate(node, bay, 0.0, 4.6)
        self.assertEqual(checks, [(grid, bay, node.footprint, 0.16, node.survey_trace)]*2)
        self.assertEqual(finished, ["parked"])

    def test_committed_reverse_tracking_error_stops_before_rechecking(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        changes, commands = [], []
        pose = patrol_route.Point(1, 2, 0, 0)
        node = SimpleNamespace(
            exploration=True, parking_locked=True, kind="parking", phase="executing_parking",
            follower=SimpleNamespace(legs=[(-1, [pose])]), retreat_requested=False,
            publish=lambda: commands.append((0.0, 0.0)), event=lambda *args, **kwargs: None,
            transition=lambda phase, detail: changes.append(phase))
        mission.replan(node, pose, 5.0, "tracking_error")
        self.assertEqual(commands, [(0.0, 0.0)])
        self.assertEqual(changes, ["holding_parking"])
        self.assertEqual(node.parking_hold, (5.0, "tracking_error", True))
        self.assertFalse(node.retreat_requested)

    def test_stopped_vehicle_inside_bay_is_verified_or_held_without_a_new_path(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        check.__globals__.update(distance=distance, behind_observed_bay_mouth=behind_observed_bay_mouth)
        target = patrol_route.Point(1, 2, 0, 0)
        footprint = Footprint(-0.55, 2.45, 1.28, 1.06)
        for lateral_error, expected in ((0.18, "verifying_park"), (0.52, "tracking_error")):
            with self.subTest(lateral_error=lateral_error):
                decisions = []
                node = SimpleNamespace(
                    parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
                    using_particle_pose=True, snapshot=lambda _: object(),
                    parking_margin=lambda: 0.1,
                    settings={"parking_clearance_m": 0.1, "final_position_m": 0.32},
                    exploration_bay=target, footprint=footprint, target=target,
                    transition=lambda phase, detail: decisions.append(phase),
                    finish_parking_hold=decisions.append)
                pose = patrol_route.Point(1, 2+lateral_error, 0, 0)
                check(node, pose, 0.07, 5.3)
                self.assertEqual(decisions, [])
                check(node, pose, 0.0, 5.4)
                self.assertEqual(decisions, [expected])

    def test_incomplete_insertion_retries_only_the_same_bay_in_reverse(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        target = patrol_route.Point(1, 2, 0, 0)
        pose = patrol_route.Point(3, 2, 0, 0)
        check.__globals__.update(behind_observed_bay_mouth=behind_observed_bay_mouth,
                                 observed_parking_pose=lambda *args: target)
        grid, planned = object(), []
        node = SimpleNamespace(
            parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
            using_particle_pose=True, snapshot=lambda _: grid, settings={"parking_clearance_m": 0.1},
            parking_margin=lambda: 0.1,
            exploration_bay=target, footprint=Footprint(-0.55, 2.45, 1.28, 1.06), target=target, survey_trace=[],
            parking_retry_used=False, parking_entry=[pose], navigation_alignment=(0, 0, 0),
            event=lambda *args, **kwargs: None,
            start_parking_reverse=lambda start, current, now: planned.append((start, current, now)) or True)
        check(node, pose, 0.0, 5.4)
        self.assertTrue(node.parking_retry_used)
        self.assertEqual(planned, [(pose, grid, 5.4)])

    def test_patrol_constructs_without_overwriting_node_handle(self):
        node = load_node_class("patrol.py", "Patrol")()
        self.assertEqual(node.handle, "underlying_ros_node")
        self.assertIsNone(node.goal_handle)
        node.tick()
        self.assertFalse(node.enabled_pub.messages[-1].data)

    def test_late_accepted_goal_is_cancelled_after_mission_changes(self):
        node = load_node_class("patrol.py", "Patrol")()
        cancelled = []
        goal = SimpleNamespace(accepted=True, cancel_goal_async=lambda: cancelled.append(True))
        old_generation = node.generation
        node.cancel_navigation()
        node.goal_response(SimpleNamespace(result=lambda: goal), old_generation)
        self.assertEqual(cancelled, [True])
        self.assertIsNone(node.goal_handle)
        self.assertFalse(node.active)

    def test_rejected_replacement_cancels_previous_navigation(self):
        node = load_node_class("patrol.py", "Patrol")()
        cancelled = []
        node.goal_handle = SimpleNamespace(cancel_goal_async=lambda: cancelled.append(True))
        node.active = node.sending = True
        node.goal_response(SimpleNamespace(result=lambda: SimpleNamespace(accepted=False)),
                           node.generation)
        self.assertEqual(cancelled, [True])
        self.assertFalse(node.active)
        self.assertFalse(node.sending)
        self.assertFalse(node.enabled_pub.messages[-1].data)
        self.assertGreater(node.hold_until, node.now())

    def test_previous_goal_result_does_not_stop_a_newer_goal(self):
        node = load_node_class("patrol.py", "Patrol")()
        node.generation = 2
        node.active = True
        node.goal_handle = object()
        goal = node.goal_handle
        node.goal_result(SimpleNamespace(result=lambda: SimpleNamespace(status=4)), 1)
        self.assertTrue(node.active)
        self.assertIs(node.goal_handle, goal)

    def test_missing_goal_response_times_out_and_invalidates_pending_reply(self):
        node = load_node_class("patrol.py", "Patrol")()
        node.map = SimpleNamespace(info=SimpleNamespace(width=1))
        node.map_time = node.now()
        node.client = SimpleNamespace(server_is_ready=lambda: True)
        node.sending = True
        node.last_send = node.now()-11.0
        node.tick()
        self.assertFalse(node.sending)
        self.assertEqual(node.generation, 1)
        self.assertFalse(node.enabled_pub.messages[-1].data)

    def test_final_target_stays_enabled_outside_lateral_goal_tolerance(self):
        node = load_node_class("patrol.py", "Patrol")()
        node.map = SimpleNamespace(info=SimpleNamespace(width=1))
        node.map_time = node.now()
        node.client = SimpleNamespace(server_is_ready=lambda: True)
        node.home = (0.0, 0.0, 0.0)
        node.leg = 2
        points = node.legs[node.leg][1]
        node.progress = node.last_target = len(points)-1
        end = points[-1]
        node.robot_pose = lambda: (end.x, end.y+0.5, end.yaw)
        node.in_map = lambda point: True
        node.active = True
        node.mode_direction = -1
        node.tick()
        self.assertTrue(node.enabled_pub.messages[-1].data)
        self.assertFalse(node.finished)

    def test_stale_map_holds_an_active_mission(self):
        node = load_node_class("patrol.py", "Patrol")()
        node.map = SimpleNamespace(info=SimpleNamespace(width=1))
        node.map_time = node.now()-6.0
        node.active = True
        node.tick()
        self.assertFalse(node.enabled_pub.messages[-1].data)
        self.assertIn("map is stale", node.logs[-1])

    def test_map_saver_start_failure_is_reported_once(self):
        node = load_node_class("patrol.py", "Patrol")()
        node.finished = True
        node.save_at = 0.0
        with tempfile.TemporaryDirectory() as temporary:
            node.root = Path(temporary)
            with patch.object(subprocess, "Popen", side_effect=OSError("missing ros2")) as start:
                node.tick()
                node.tick()
                self.assertEqual(start.call_count, 1)
        self.assertTrue(node.save_reported)
        self.assertIn("could not start", node.logs[-1])

    def test_drive_guard_constructs_and_holds_without_sensor_data(self):
        node = load_node_class("drive_guard.py", "DriveGuard")()
        self.assertEqual(node.handle, "underlying_ros_node")
        node.tick()
        command = node.publisher.messages[-1]
        self.assertEqual(command.linear.x, 0.0)
        self.assertEqual(command.angular.z, 0.0)


if __name__ == "__main__":
    unittest.main()
