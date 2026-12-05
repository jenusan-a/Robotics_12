"""Sensor-driven exploration, parking-space comparison and supervised execution."""

import csv
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import numpy as np

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point as RosPoint, PoseArray, Twist
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .. import PROJECT_ROOT
from ..common.geometry import Point, aligned_aisle, distance, in_box, inverse, transform, wrap
from .ros_io import (SCAN_TOPICS, from_pose, pose_message, scan_pose, spin_until_stopped,
                             stamp_seconds, twist, xyz_yaw, yaw)
from ..common.vehicle import Footprint
from ..wp2_space_assessment.assessment import behind_observed_bay_mouth, slot_score
from ..wp2_space_assessment.bay_assessor import BayAssessor
from ..wp2_space_assessment.candidates import row_axis_vote
from ..wp3_manoeuvre.planner import ManoeuvrePlanner
from ..wp3_manoeuvre.reverse_parking import analytical_parking
from ..wp3_manoeuvre.swept_path import audit_path
from ..wp5_mapping.occupancy import scan_rays
from ..wp5_mapping.world_model import WorldModel
from ..wp6_control.safety import MovingReturns, survey_motion_limit
from ..wp6_control.tracking import PathFollower, survey_speed_profile


class ParkingMission(Node):
    TRANSIENT_STOP_REASONS = (
        "starting",
        "commanded_stop",
        "waiting_for_command_or_odometry",
        "waiting_for_current_scan_transforms",
        "stopping_before_reverse",
    )

    def __init__(self):
        super().__init__("parking_mission", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("output_root", "")
        self.declare_parameter("entrance_start", True)
        self.declare_parameter("localization_offset", [0.0, 0.0, 0.0])
        project = PROJECT_ROOT
        self.settings = json.loads((project/"config/parking.json").read_text())
        self.robot = json.loads((project/"config/limo.json").read_text())
        self.footprint = Footprint.from_robot(self.robot)
        output_root = self.get_parameter("output_root").value or str(project/"results")
        name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.output = Path(output_root)/name
        self.output.mkdir(parents=True)
        self.samples_file = (self.output/"run.csv").open("w", newline="", encoding="utf-8")
        self.samples = csv.writer(self.samples_file)
        self.samples.writerow(("sim_s", "phase", "guard", "odom_x", "odom_y", "odom_heading",
                               "odom_v", "odom_yaw_rate", "request_v", "request_yaw_rate",
                               "final_v", "final_yaw_rate", "steering_left", "steering_right",
                               "imu_yaw_rate", "world_rear_x", "world_rear_y", "world_heading",
                               "odom_stamp_s", "joint_stamp_s", "imu_stamp_s", "world_stamp_s",
                               "navigation_source", "nav_map_x", "nav_map_y", "nav_map_heading"))
        self.events_file = (self.output/"decisions.jsonl").open("w", encoding="utf-8")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command = self.create_publisher(Twist, "/parking/requested_cmd", 10)
        self.status = self.create_publisher(String, "/parking/status", latched)
        self.path_publisher = self.create_publisher(RosPath, "/parking/active_path", latched)
        self.inspection_publisher = self.create_publisher(MarkerArray, "/parking/inspection_markers", latched)
        self.map_publisher = self.create_publisher(OccupancyGrid, "/parking/evidence_map", latched)
        self.world = WorldModel(self.settings["grid_resolution_m"], SCAN_TOPICS,
                                self.get_parameter("localization_offset").value)
        self.planner = ManoeuvrePlanner(self.footprint, self.settings)
        self.pending_scans = {}
        for topic in SCAN_TOPICS:
            self.create_subscription(LaserScan, topic, lambda msg, t=topic: self.on_scan(t, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(String, "/parking/guard", self.on_guard, latched)
        self.create_subscription(JointState, "/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/parking/evaluation_pose", self.on_truth, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_final_command, qos_profile_sensor_data)
        self.odom = self.truth = self.imu = self.joints = self.final_command = None
        self.guard = "starting"
        self.phase = "initializing"
        self.epoch = None
        self.boot_wall = time.monotonic()
        self.next_choice = 0.0
        self.last_sample = self.last_grid = -math.inf
        # Overview start: explore the unknown lot from the entrance. Otherwise the
        # vehicle starts beside one test bay and searches the map around it.
        overview = self.get_parameter("entrance_start").value
        self.route_started = not overview
        self.exploration = overview
        if self.exploration:
            self.create_subscription(String, "/parking/opening_measurements", self.on_opening_measurement, 10)
        self.planning_map = self.create_publisher(OccupancyGrid, "/parking/planning_map", latched) if self.exploration else None
        self.last_planning_map = -math.inf
        self.last_safety_review = -math.inf
        self.inspection_marker_counts = {}
        self.map_worker = ThreadPoolExecutor(max_workers=1) if self.exploration else None
        self.localization_job = None
        self.last_particles = -math.inf
        self.particles_pub = self.create_publisher(PoseArray, "/parking/pf_particles", 1)
        self.bays = BayAssessor(
            self.footprint, self.settings["parking_clearance_m"], self.settings["bay_confirm_s"])
        self.parking_locked = False
        self.parking_hold = None
        self.parking_retry_used = False
        self.parking_reverse_profile = None
        self.parking_wall_refined = False
        self.moving_returns = MovingReturns(minimum_interval=0.09)
        self.motion_scan = None
        self.last_motion_scan = -math.inf
        self.motion_history = deque()
        self.follower = self.plan = self.grid = self.target = self.plan_goal = None
        self.staged = False
        self.kind = ""
        self.plan_id = 0
        self.path_start = None
        self.requested = (0.0, 0.0)
        self.last_motion = self.stopped_since = None
        self.paused_since = None
        self.last_motion_pose = None
        self.park_anchor = None
        self.complete = False
        self.create_timer(0.10, self.tick)
        self.create_timer(0.15, self.insert_scans)
        if self.exploration:
            self.create_timer(0.45, self.update_planning_map)
        self.create_timer(0.10, self.track_motion)
        self.create_timer(0.32, self.update_localization)
        self.create_timer(1.0, self.check_startup_timeout, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Parking run evidence: {self.output}")

    @property
    def scan_stamps(self):
        return self.world.scan_stamps

    @property
    def axis_vote(self):
        return self.world.axis_vote

    @property
    def survey_trace(self):
        return self.world.survey_trace

    @property
    def using_particle_pose(self):
        return self.world.using_particle_pose

    @using_particle_pose.setter
    def using_particle_pose(self, value):
        self.world.using_particle_pose = value

    @property
    def navigation_alignment(self):
        return self.world.navigation_alignment

    @navigation_alignment.setter
    def navigation_alignment(self, value):
        self.world.navigation_alignment = value

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def check_startup_timeout(self):
        if not self.complete and self.epoch is None and time.monotonic()-self.boot_wall > 100.0:
            self.finish("failed", "startup_timed_out_waiting_for_sensors_slam_or_planner")

    def on_scan(self, topic, message):
        self.pending_scans[topic] = message
        if topic == SCAN_TOPICS[0] and self.exploration:
            self.motion_scan = message

    def track_motion(self):
        if self.complete or self.motion_scan is None:
            return
        scan = self.motion_scan
        stamp = stamp_seconds(scan.header.stamp)
        if stamp <= self.last_motion_scan or not 0 <= self.now()-stamp <= 0.35:
            return
        pose = scan_pose(self.buffer, scan)
        if pose is None:
            return
        self.last_motion_scan = stamp
        rays = list(scan_rays(scan, pose, 14.0))
        if not rays or len(rays) < 0.65*len(scan.ranges):
            return
        hits = np.asarray([(x, y) for x, y, hit in rays if hit]).reshape(-1, 2)
        self.moving_returns.update(hits, stamp)
        moving = self.moving_returns.active(stamp)
        if moving is not None and moving.size:
            self.motion_history.append((stamp, moving[:, 0].copy()))
        history_age = self.settings["exploration_motion_memory_s"] if self.exploration else 5.0
        while self.motion_history and stamp-self.motion_history[0][0] > history_age:
            self.motion_history.popleft()

    def insert_scans(self):
        if self.complete:
            return
        for topic, scan in list(self.pending_scans.items()):
            stamp = stamp_seconds(scan.header.stamp)
            if self.now()-stamp > 0.7:
                del self.pending_scans[topic]
                continue
            pose = scan_pose(self.buffer, scan)
            if pose is None:
                continue
            del self.pending_scans[topic]
            self.world.insert_scan(topic, stamp, scan, pose, exploration=self.exploration,
                                   axis_voter=row_axis_vote)

    def on_odom(self, msg):
        self.odom = msg

    def on_map(self, msg):
        info = msg.info
        origin = info.origin.position
        self.world.record_slam_map(msg.data, info.width, info.height, info.resolution,
                                   (origin.x, origin.y, yaw(info.origin.orientation)), self.now())

    def prepare_online_localization(self, pose, now, slam_alignment):
        if self.localization_job is not None:
            if not self.localization_job.done():
                return
            job, self.localization_job = self.localization_job, None
            try:
                model = job.result()
            except (ValueError, MemoryError) as error:
                self.get_logger().warning(f"Could not prepare localization map: {error}")
                return
            started = self.world.apply_localization_model(
                model, slam_alignment, allow_swap=(self.kind != "parking" and self.bays.pending_bay is None))
            if started is not None:
                self.event(started[0], **started[1])
            return
        if self.world.should_refresh_model(pose, now, busy=(self.kind == "parking" or self.bays.pending_bay is not None)):
            fn, args = self.world.build_likelihood_args()
            self.localization_job = self.map_worker.submit(fn, *args)

    def update_localization(self):
        if self.complete or self.world.localization is None or self.motion_scan is None:
            return
        scan = self.motion_scan
        stamp = stamp_seconds(scan.header.stamp)
        if stamp <= self.world.localization_stamp or not 0 <= self.now()-stamp <= 0.42:
            return
        pose = scan_pose(self.buffer, scan)
        if pose is None:
            return
        outcome = self.world.update_localization_scan(stamp, scan, pose)
        if outcome is None:
            return
        event, payload, sample = outcome
        if sample is not None and stamp-self.last_particles >= 0.6 and self.particles_pub.get_subscription_count():
            cloud = PoseArray()
            cloud.header.frame_id = "map"
            cloud.header.stamp = scan.header.stamp
            cloud.poses = [pose_message(Point(float(x), float(y), float(angle), 0), "map",
                                        scan.header.stamp).pose for x, y, angle in sample]
            self.particles_pub.publish(cloud)
            self.last_particles = stamp
        if payload is not None:
            self.event(event, **payload)

    def on_guard(self, msg):
        self.guard = msg.data

    def on_joints(self, msg):
        self.joints = msg

    def on_imu(self, msg):
        self.imu = msg

    def on_truth(self, msg):
        self.truth = msg

    def on_opening_measurement(self, msg):
        if self.complete:
            return
        try:
            evidence = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(evidence, dict) and "event" not in evidence and "sim_s" not in evidence:
            self.event("opening_measured", **evidence)

    def on_final_command(self, msg):
        self.final_command = msg

    def publish(self, v=0.0, w=0.0):
        self.requested = (v, w)
        self.command.publish(twist(v, w))

    def event(self, event, **values):
        record = {"sim_s": round(self.now(), 3), "event": event, **values}
        self.events_file.write(json.dumps(record, allow_nan=False)+"\n")
        self.events_file.flush()

    def transition(self, phase, detail):
        if phase != self.phase:
            self.phase = phase
            self.status.publish(String(data=f"{phase}: {detail}"))
            self.get_logger().info(f"{phase}: {detail}")
            self.event(phase, detail=detail)

    def log_sample(self, now):
        if not self.odom or now-self.last_sample < 0.2:
            return
        self.last_sample = now
        odom = from_pose(self.odom.pose.pose)
        odom_twist = self.odom.twist.twist
        truth = from_pose(self.truth.pose.pose) if self.truth else None
        navigation = (transform(odom, self.navigation_alignment)
                      if self.navigation_alignment is not None else None)
        source = ("particle_filter" if self.using_particle_pose else "slam_toolbox") if navigation else None
        joints = dict(zip(self.joints.name, self.joints.position)) if self.joints else {}
        self.samples.writerow((round(now, 3), self.phase, self.guard, odom.x, odom.y, odom.yaw,
                               odom_twist.linear.x, odom_twist.angular.z, *self.requested,
                               self.final_command.linear.x if self.final_command else None,
                               self.final_command.angular.z if self.final_command else None,
                               joints.get("front_left_steering_joint"), joints.get("front_right_steering_joint"),
                               self.imu.angular_velocity.z if self.imu else None,
                               truth.x if truth else None, truth.y if truth else None, truth.yaw if truth else None,
                               stamp_seconds(self.odom.header.stamp),
                               stamp_seconds(self.joints.header.stamp) if self.joints else None,
                               stamp_seconds(self.imu.header.stamp) if self.imu else None,
                               stamp_seconds(self.truth.header.stamp) if self.truth else None, source,
                               navigation.x if navigation else None, navigation.y if navigation else None,
                               navigation.yaw if navigation else None))
        self.samples_file.flush()

    def snapshot(self, now):
        grid = self.world.snapshot(exploration=self.exploration)
        if grid is not None and now-self.last_grid >= 1.0:
            self.map_publisher.publish(self.grid_message(grid, grid.probabilities()))
            self.last_grid = now
        return grid

    def grid_message(self, grid, data):
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = "odom", self.get_clock().now().to_msg()
        msg.info.resolution, msg.info.width, msg.info.height = grid.resolution, grid.width, grid.height
        msg.info.origin.position.x = grid.origin[0]*grid.resolution
        msg.info.origin.position.y = grid.origin[1]*grid.resolution
        msg.info.origin.orientation.w = 1.0
        msg.data = data
        return msg

    def update_planning_map(self):
        if self.complete:
            return
        now = self.now()
        grid = self.snapshot(now)
        if grid is None:
            return
        self.planning_map.publish(self.grid_message(grid, WorldModel.planning_costs(grid)))
        self.last_planning_map = now

    def map_alignment(self):
        alignment = self.buffer.lookup_transform("map", "odom", Time())
        if abs(self.now()-stamp_seconds(alignment.header.stamp)) > 3.0:
            raise RuntimeError("stale SLAM alignment")
        return xyz_yaw(alignment.transform)

    def request_plan(self, pose, target, kind, grid, alignment, staging=None):
        goal = ComputePathToPose.Goal()
        now = self.get_clock().now().to_msg()
        self.plan_goal = target if staging is None else staging
        self.staged = staging is not None
        frame = "odom" if self.exploration else "map"
        alignment = (0, 0, 0) if self.exploration else alignment
        goal.goal = pose_message(transform(self.plan_goal, alignment), frame, now)
        goal.start = pose_message(transform(pose, alignment), frame, now)
        goal.use_start = True
        goal.planner_id = "GridBased"
        self.plan_id += 1
        token = self.plan_id
        self.plan = (token, self.now(), alignment, pose, None)
        self.kind, self.target, self.grid = kind, target, grid
        if self.exploration:
            self.event("map_plan_requested", task=kind, goal=[self.plan_goal.x, self.plan_goal.y, self.plan_goal.yaw])
        self.transition(f"planning_{kind}", "The vehicle is held while the route is planned.")
        self.client.send_goal_async(goal).add_done_callback(lambda result: self.plan_response(result, token))

    def plan_response(self, result, token):
        try:
            handle = result.result()
            if not self.plan or token != self.plan[0]:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.plan_failed("planner_rejected")
                return
            self.plan = (*self.plan[:4], handle)
            handle.get_result_async().add_done_callback(lambda future: self.plan_result(future, token))
        except Exception as error:
            if self.plan and token == self.plan[0]:
                self.plan_failed(f"planner_request_error: {error}")

    def plan_result(self, result, token):
        if not self.plan or self.plan[0] != token:
            return
        _, _, alignment, start, _ = self.plan
        try:
            response = result.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED:
                self.plan_failed(f"planner_result_{response.result.error_code}")
                return
            if response.result.path.header.frame_id != ("odom" if self.exploration else "map"):
                self.plan_failed("unexpected_path_frame")
                return
            points = [transform(from_pose(pose.pose), inverse(alignment))
                      for pose in response.result.path.poses]
            verdict = self.planner.check_path(
                points, start, self.plan_goal, self.target, kind=self.kind, staged=self.staged,
                exploration=self.exploration, using_particle_pose=self.using_particle_pose,
                route_started=self.route_started,
                snapshot=lambda: self.snapshot(self.now()) if self.exploration else self.grid,
                crosses_motion=lambda legs: self.path_crosses_motion(legs, self.now()))
            points, legs = verdict.points, verdict.legs
            if self.exploration and self.kind == "survey" and legs is not None:
                self.event("survey_path_checked", plan_id=token, outcome=verdict.reason or "accepted",
                           map_stamp=max(self.scan_stamps.values(), default=0.0),
                           path=[[point.x, point.y, point.yaw] for point in points])
            if verdict.reason:
                self.plan_failed(verdict.reason, verdict.conflict)
                return
        except Exception as error:
            self.plan_failed(f"invalid_plan: {error}")
            return
        self.plan = None
        if self.kind == "parking":
            self.event("comparison", goal=[self.target.x, self.target.y, self.target.yaw],
                       final_pose_only=True, swept_path="accepted", direction_changes=len(legs)-1,
                       staged_reverse=self.staged)
        self.follow(start, points, legs)

    def follow(self, start, points, legs):
        self.publish_path(points, "odom")
        limits = None
        if self.exploration and self.kind == "survey":
            limits = (self.settings["exploration_cruise_m_s"], self.settings["braking_m_s2"])
        self.follower = PathFollower(legs, survey_limits=limits)
        self.survey_clearance_limited = False
        self.path_start = start
        if self.kind == "survey":
            self.record_survey_pose(start)
        self.last_motion_pose, self.last_motion = start, self.now()
        if self.exploration and self.kind == "parking" and not self.parking_locked:
            self.event("exploration_parking_committed", using_particle_pose=self.using_particle_pose)
        if self.exploration and self.kind == "parking":
            self.parking_locked = True
            self.parking_reverse_profile = survey_speed_profile(
                legs[-1][1], self.settings["exploration_reverse_m_s"], self.settings["braking_m_s2"],
                curve_acceleration=0.065)
        self.transition(f"executing_{self.kind}", "Path accepted after full-footprint inspection.")

    def publish_path(self, points, frame, publisher=None):
        path = RosPath()
        path.header.frame_id, path.header.stamp = frame, self.get_clock().now().to_msg()
        path.poses = [pose_message(point, frame, path.header.stamp) for point in points]
        (publisher if publisher is not None else self.path_publisher).publish(path)

    def cancel_plan(self):
        if self.plan and self.plan[4] is not None:
            self.plan[4].cancel_goal_async()
        self.plan = None

    def plan_failed(self, reason, conflict=None):
        attempt = self.plan
        self.cancel_plan()
        target = [self.target.x, self.target.y, self.target.yaw]
        if self.exploration:
            if self.kind == "parking":
                if self.parking_locked:
                    self.finish_parking_hold(reason)
                    return
                staging = self.planner.reconsider_parking_entry(reason, self.using_particle_pose) if attempt else None
                if staging is not None:
                    self.event("parking_start_reconsidered", reason=reason)
                    self.request_plan(attempt[3], self.target, "parking", self.snapshot(self.now()),
                                      self.navigation_alignment, staging=staging)
                    return
                self.event("comparison", goal=target, final_pose_only=True, swept_path=reason)
                self.reject_exploration_bay(self.bays.exploration_bay, reason)
            else:
                self.planner.record_survey_plan_failure(
                    self.target, self.now(), exploration=True, reason=reason, start=attempt[3] if attempt else None,
                    conflict=conflict, transient=reason in self.TRANSIENT_STOP_REASONS)
                self.event("survey_target_rejected", goal=target, reason=reason,
                           sweep_pose=[conflict.x, conflict.y, conflict.yaw] if conflict else None)
            self.next_choice = self.now()+0.4
            self.transition("choosing", reason)
            return
        if self.kind == "parking":
            staging = self.planner.staged_parking_fallback(
                self.target, self.grid, reason, self.staged) if attempt else None
            if staging is not None:
                self.event("direct_parking_plan_rejected", goal=target, reason=reason)
                self.request_plan(attempt[3], self.target, self.kind, self.grid, attempt[2], staging=staging)
                return
            self.event("comparison", goal=target, final_pose_only=True, swept_path=reason)
            self.planner.record_parking_failure(self.target, self.now())
        else:
            self.event("survey_target_rejected", goal=target, reason=reason)
            self.planner.record_survey_plan_failure(self.target, self.now(), exploration=False, reason=reason)
        self.next_choice = self.now()+0.25
        self.transition("choosing", reason)

    def choose(self, pose, now, alignment):
        self.grid = self.snapshot(now)
        if self.grid is None:
            return
        if self.exploration:
            self.choose_exploration(pose, now, alignment)
            return
        if self.planner.take_retreat_request() and self.start_retreat(pose, now):
            return
        recent = self.planner.recent_parking_failures(now)
        heading = aligned_aisle(pose.yaw, self.axis_vote)
        margin = self.settings["parking_clearance_m"]
        if self.route_started:
            for target, legs, unsafe in analytical_parking(
                    self.grid, pose, heading, self.footprint, recent, self.settings["planning_radius_m"],
                    margin, survey_trace=self.survey_trace, score_bay=slot_score):
                self.event("comparison", goal=[target.x, target.y, target.yaw], final_pose_only=True,
                           swept_path=unsafe or "accepted", source="analytical_reverse_arc")
                if not unsafe:
                    self.kind, self.target = "parking", target
                    self.follow(pose, legs[0][1], legs)
                    return
        candidates = self.bays.scenario_candidates(
            self.grid, pose, recent, heading, self.axis_vote, self.route_started, self.survey_trace)
        if candidates:
            self.request_plan(pose, candidates[0], "parking", self.grid, alignment)
            return
        goals = self.world.scenario_survey_goals(self.grid, pose, self.footprint, self.planner.visited, self.planner.rejected, now)
        if goals:
            self.request_plan(pose, goals[0], "survey", self.grid, alignment)
        else:
            self.transition("waiting_for_clear_route", "Continue observing while stationary.")
            self.next_choice = now+2.0

    def choose_exploration(self, pose, now, alignment):
        if now-self.last_planning_map > 1.5 or now-self.epoch < 1.5:
            return
        if self.planner.take_retreat_request() and self.recover_exploration(pose, now):
            return
        if self.inspect_exploration_bays(pose, now, self.grid):
            return
        goals = self.world.exploration_survey_goals(
            self.grid, pose, self.footprint, self.settings, self.planner.survey_blockages,
            self.planner.survey_failures, self.bays.bay_candidates, audit=audit_path, now=now)
        if goals:
            self.request_plan(pose, goals[0], "survey", self.grid, alignment)
        elif now-self.epoch < 8.0:
            self.next_choice = now+0.5
        elif not self.recover_exploration(pose, now):
            self.finish("failed", "no_new_reachable_observation_or_verified_bay")

    def path_crosses_motion(self, legs, now):
        bounds = self.footprint.bounds(0.50)
        history = [(stamp, centres) for stamp, centres in self.motion_history
                   if now-stamp <= self.settings["exploration_motion_memory_s"]]
        if len(history) < 3:
            return False
        samples = []
        for _, points in legs:
            for a, b in zip(points, points[1:]):
                length = distance(a, b)
                count = max(1, math.ceil(length/0.35))
                delta = wrap(b.yaw-a.yaw)
                samples.extend(Point(a.x+(b.x-a.x)*fraction, a.y+(b.y-a.y)*fraction,
                                     a.yaw+delta*fraction, 0)
                               for fraction in (i/count for i in range(count)))
            samples.append(points[-1])
        stamps = []
        for stamp, centres in history:
            if any(in_box(centres, point, bounds).any() for point in samples):
                stamps.append(stamp)
        return len(stamps) >= 3 and stamps[-1]-stamps[0] >= 0.35

    def inspect_exploration_bays(self, pose, now, grid):
        inspection = self.bays.inspect_exploration(
            grid, pose, now, self.route_started, self.axis_vote, self.using_particle_pose, self.survey_trace)
        for bay in inspection.observed:
            self.event("bay_observed", goal=[bay.x, bay.y, bay.yaw])
        if inspection.target is None:
            return False
        self.begin_live_confirmation(inspection.target)
        self.follower = None
        return True

    def reject_exploration_bay(self, bay, reason):
        self.bays.reject(bay)
        self.event("live_bay_rejected", reason=reason, goal=[bay.x, bay.y, bay.yaw])
        if reason in ("moving_obstacle_in_mouth", "moving_obstacle_in_sweep"):
            back, front, width = self.footprint.bounds(0.35)
            self.show_inspection("live_bay", "Rejected | moving obstacle in the approach",
                                 [(bay, (back, front+2.2, width), (1.0, 0.26, 0.12))], fill=True)

    def confirm_exploration_bay(self, pose, speed, now):
        self.publish()
        if not self.bays.ready_to_confirm(speed, now, self.scan_stamps, self.using_particle_pose):
            return
        grid = self.snapshot(now)
        confirmation = self.bays.confirm(
            grid, self.using_particle_pose, self.survey_trace, self.path_crosses_motion, now)
        target = confirmation.target
        if target is not None:
            self.event("bay_geometry_confirmed", goal=[target.x, target.y, target.yaw])
        if confirmation.rejection is not None:
            self.reject_exploration_bay(self.bays.exploration_bay, confirmation.rejection)
            detail = ("Recurring motion crosses the bay entrance." if target is not None
                      else "Candidate could not be confirmed from standstill.")
            self.transition("choosing", detail)
            return
        corrected = self.wall_aligned_target(target, grid)
        if corrected is not None:
            self.event("parking_heading_aligned_to_wall", previous_yaw=target.yaw, target_yaw=corrected.yaw)
            target = corrected
        self.planner.choose_parking_entry(grid, pose, target, crosses_motion=lambda legs: self.path_crosses_motion(legs, now))
        self.request_plan(pose, target, "parking", grid, self.navigation_alignment, staging=self.planner.staging)

    def recover_exploration(self, pose, now):
        legs = self.planner.recover_exploration(
            self.grid, pose, now, crosses_motion=lambda path: self.path_crosses_motion(path, now))
        if not legs:
            return False
        direction, points = legs[0]
        self.kind, self.target = "recovery", points[-1]
        self.event("local_recovery", direction=direction, goal=[self.target.x, self.target.y, self.target.yaw])
        self.follow(pose, points, legs)
        return True

    def begin_live_confirmation(self, target):
        self.bays.begin_confirmation(target)
        self.event("live_bay_candidate", goal=[target.x, target.y, target.yaw])
        self.transition("confirming_bay", "Stopping to confirm the observed bay and reverse path.")
        self.publish()

    def show_inspection(self, scenario, detail, outlines=(), returns=(), *, fill=False):
        stamp = self.get_clock().now().to_msg()
        markers = []

        def marker(kind, color):
            item = Marker()
            item.header.frame_id, item.header.stamp = "odom", stamp
            item.ns, item.id = f"parking_test_{scenario}", len(markers)
            item.type, item.action = kind, Marker.ADD
            item.pose.orientation.w = 1.0
            item.color.r, item.color.g, item.color.b, item.color.a = (*color, 1.0)
            item.lifetime.sec = 10
            markers.append(item)
            return item

        if not detail.startswith("Rejected"):
            outlines, returns = (), ()
        for pose, bounds, color in outlines:
            back, front, width = bounds
            corners = [transform(Point(x, y, 0, 0), (pose.x, pose.y, pose.yaw))
                       for x, y in ((back, -width), (front, -width), (front, width),
                                    (back, width), (back, -width))]
            outline = marker(Marker.LINE_STRIP, color)
            outline.scale.x = 0.15
            outline.points = [RosPoint(x=p.x, y=p.y, z=0.24) for p in corners]
            if fill:
                area = marker(Marker.TRIANGLE_LIST, color)
                area.scale.x = area.scale.y = area.scale.z = 1.0
                area.color.a = 0.26
                area.points = [RosPoint(x=corners[i].x, y=corners[i].y, z=0.23)
                               for i in (0, 1, 2, 0, 2, 3)]
        if returns:
            points = marker(Marker.SPHERE_LIST, (1.0, 0.74, 0.14))
            points.scale.x = points.scale.y = points.scale.z = 0.42
            points.points = [RosPoint(x=float(x), y=float(y), z=0.30) for x, y in returns]
        count = len(markers)
        for _ in range(count, self.inspection_marker_counts.get(scenario, 0)):
            marker(Marker.LINE_STRIP, (1.0, 1.0, 1.0)).action = Marker.DELETE
        self.inspection_marker_counts[scenario] = count
        self.inspection_publisher.publish(MarkerArray(markers=markers))
        self.event("inspection_visualized", station=scenario, label=detail,
                   body_outlines=len(outlines), tracked_returns=len(returns))

    def start_retreat(self, pose, now):
        legs, from_history = self.planner.start_retreat(
            self.grid, pose, now, exploration=self.exploration, route_started=self.route_started)
        if not legs:
            return False
        _, points = legs[0]
        self.kind, self.target = "recovery", points[-1]
        self.follower = PathFollower(legs)
        self.path_start, self.last_motion_pose, self.last_motion = pose, pose, now
        detail = ("Retrace a short, observed portion of the previous route." if from_history
                  else "Move slowly through observed clear space before choosing another route.")
        self.transition("executing_recovery", detail)
        return True

    def replan(self, pose, now, reason):
        insertion = self.phase == "verifying_park" or bool(self.follower and len(self.follower.legs) == 1)
        self.follower = None
        self.publish()
        self.event("execution_interrupted", task=self.kind, reason=reason)
        if self.exploration:
            if self.kind == "parking":
                if self.parking_locked:
                    if self.phase == "verifying_park":
                        self.finish_parking_hold(reason)
                    else:
                        self.parking_hold = (now, reason, insertion)
                        self.transition("holding_parking", "Stopped to recheck the committed bay.")
                    return
                self.reject_exploration_bay(self.bays.exploration_bay, reason)
        self.planner.record_interruption(
            self.kind, self.target, pose, now, exploration=self.exploration,
            transient=reason in self.TRANSIENT_STOP_REASONS)
        self.next_choice = now+0.6
        self.transition("choosing", reason)

    def finish_parking_hold(self, reason):
        self.finish("failed", "parking_held_"+reason,
                    target_odom=[self.target.x, self.target.y, self.target.yaw])

    def wall_aligned_target(self, target, grid):
        if grid is None:
            return None
        return self.bays.wall_aligned_target(target, grid, self.world.low_wall_scans(12.0), self.survey_trace)

    def start_parking_reverse(self, pose, grid, now, target=None):
        if grid is None:
            return False
        target = self.target if target is None else target
        legs = self.planner.parking_reverse(grid, pose, target, crosses_motion=lambda path: self.path_crosses_motion(path, now))
        if not legs:
            return False
        self.target = target
        self.follow(pose, legs[0][1], legs)
        return True

    def recheck_committed_parking(self, pose, speed, now):
        since, reason, insertion = self.parking_hold
        if abs(speed) > 0.035 or not all(stamp > since for stamp in self.scan_stamps.values()):
            return
        if not self.using_particle_pose and now-since < self.settings["obstacle_wait_s"]:
            return
        self.parking_hold = None
        grid = self.snapshot(now)
        if grid is None or not self.using_particle_pose:
            self.finish_parking_hold("localization_or_map_unavailable")
            return
        bay = self.bays.exploration_bay
        inside = behind_observed_bay_mouth(pose, bay, self.footprint)
        if inside and distance(pose, self.target) <= self.settings["final_position_m"]:
            self.stopped_since = self.park_anchor = None
            self.transition("verifying_park", "Rechecking the stopped vehicle inside the bay.")
            return
        if inside or reason != "tracking_error" or self.parking_retry_used:
            self.finish_parking_hold(reason)
            return
        if not self.bays.qualifies(grid, self.target, True, self.survey_trace):
            self.finish_parking_hold("bay_unverified")
            return
        self.parking_retry_used = True
        self.event("committed_bay_retry", reverse_only=insertion, reason=reason)
        if insertion:
            if not self.start_parking_reverse(pose, grid, now):
                self.finish_parking_hold("no_clear_reverse_connection")
            return
        self.request_plan(pose, self.target, "parking", grid, self.navigation_alignment, staging=self.planner.staging)

    def record_survey_pose(self, pose):
        self.world.record_survey_pose(pose)

    def drive(self, pose, speed, now):
        if self.kind == "survey":
            self.record_survey_pose(pose)
        if distance(pose, self.last_motion_pose) > 0.14:
            self.last_motion_pose, self.last_motion = pose, now
            self.planner.record_travel(pose)
            if self.kind == "survey" and distance(pose, self.path_start) > 0.50:
                self.route_started = True
        transient = self.guard in getattr(self, "TRANSIENT_STOP_REASONS", ())
        wait = (2.8 if self.exploration and self.kind == "survey" and not transient
                else self.settings["obstacle_wait_s"])
        if now-self.last_motion > wait:
            self.replan(pose, now, self.guard if self.guard != "motion_clear" else "no_progress")
            return
        if self.exploration and now-self.last_safety_review >= 0.55:
            self.last_safety_review = now
            direction, points = self.follower.legs[0]
            ahead = [point for point in points[self.follower.index:] if distance(pose, point) <= 2.8]
            if ahead and self.path_crosses_motion([(direction, [pose, *ahead])], now):
                self.replan(pose, now, "moving_obstacle_in_sweep")
                return
        if self.exploration and self.kind == "survey":
            if now >= self.bays.next_slot_search and self.inspect_exploration_bays(pose, now, self.snapshot(now)):
                return
        tight = self.kind == "parking"
        direction = self.follower.legs[0][0]
        if self.kind == "recovery":
            cruise = 0.40 if self.exploration else 0.30
        elif self.exploration:
            cruise = self.settings["exploration_reverse_m_s" if direction < 0 else
                                   "exploration_approach_m_s" if tight else "exploration_cruise_m_s"]
        else:
            cruise = self.settings["reverse_speed_m_s" if direction < 0 else
                                   "approach_speed_m_s" if tight else "survey_speed_m_s"]
        reverse_insertion = self.exploration and tight and direction < 0 and len(self.follower.legs) == 1
        if (reverse_insertion and not self.parking_wall_refined and 1.25 <= distance(pose, self.target) <= 3.6
                and abs(wrap(pose.yaw-self.target.yaw)) < 0.30):
            grid = self.snapshot(now)
            corrected = self.wall_aligned_target(self.target, grid)
            old_heading = self.target.yaw
            if corrected is not None and self.start_parking_reverse(pose, grid, now, target=corrected):
                self.parking_wall_refined = True
                self.event("parking_heading_refined_in_reverse", previous_yaw=old_heading, target_yaw=corrected.yaw)
        action, v, w, _ = self.follower.update(pose, speed, cruise,
                                                self.settings["braking_m_s2"], tight,
                                                speed_profile=self.parking_reverse_profile if reverse_insertion else None,
                                                inspection_approach=self.exploration and self.kind == "survey",
                                                staging_approach=self.exploration and tight and self.staged
                                                and len(self.follower.legs) > 1,
                                                align_final=reverse_insertion)
        if action == "deviated":
            self.replan(pose, now, "tracking_error")
        elif action == "settled":
            self.publish()
            self.follower = None
            if tight:
                self.stopped_since = None
                self.park_anchor = None
                self.transition("verifying_park", "Confirming position, heading and stable standstill.")
            else:
                self.planner.record_waypoint(pose)
                self.next_choice = now+0.15
                self.transition("choosing", "Survey waypoint reached.")
        else:
            if self.exploration and self.kind == "survey" and action == "drive" and v:
                grid = self.snapshot(now)
                if grid is None:
                    self.publish()
                    return
                curvature_limit = 1.0/self.settings["planning_radius_m"]
                requested = max(-curvature_limit, min(curvature_limit, w/v))
                measured = self.odom.twist.twist.angular.z/speed if abs(speed) > 0.15 else requested
                measured = max(-curvature_limit, min(curvature_limit, measured))
                limit, conflict = survey_motion_limit(
                    grid, pose, self.footprint, (requested, measured), math.copysign(max(abs(v), abs(speed)), v),
                    self.settings["braking_m_s2"], self.settings["reaction_time_s"],
                    self.settings["exploration_survey_margin_m"]-0.16)
                limited = conflict is not None and limit < abs(v)
                if limited and not self.survey_clearance_limited:
                    self.event("survey_live_clearance_limited", plan_id=self.plan_id,
                               actual_pose=[pose.x, pose.y, pose.yaw],
                               projected_conflict=[conflict.x, conflict.y, conflict.yaw],
                               requested_speed=abs(v), safe_speed=limit)
                self.survey_clearance_limited = limited
                if limited:
                    if limit <= 0.035 and abs(speed) <= 0.035:
                        self.replan(pose, now, "live_map_clearance")
                        return
                    w *= limit/abs(v)
                    v = math.copysign(limit, v)
            self.publish(v, w)
            if action == "shift":
                if self.exploration and tight and self.staged and len(self.follower.legs) == 1:
                    if not self.start_parking_reverse(pose, self.snapshot(now), now):
                        self.replan(pose, now, "tracking_error")
                        return
                self.last_motion = now
                self.event("direction_change", stopped_v=speed)

    def validate_park(self, pose, speed, now):
        position = distance(pose, self.target)
        heading = math.degrees(abs(wrap(pose.yaw-self.target.yaw)))
        grid = self.snapshot(now)
        margin = self.settings["parking_clearance_m"]
        if not self.bays.qualifies(grid, self.target, self.exploration, self.survey_trace):
            self.replan(pose, now, "target_no_longer_qualifies_as_parking_bay")
            return
        joints = dict(zip(self.joints.name, self.joints.position)) if self.joints else {}
        centered = all(abs(joints.get(f"front_{side}_steering_joint", math.inf)) < 0.12
                       for side in ("left", "right"))
        blocked, observed = grid.area(pose, self.footprint.bounds(margin, parked=centered))
        if (blocked or observed < 0.94 or position > self.settings["final_position_m"]
                or heading > self.settings["final_yaw_deg"]):
            self.replan(pose, now, "failed_final_pose_or_clearance")
            return
        if abs(speed) > 0.035 or (self.park_anchor and distance(pose, self.park_anchor) > 0.035):
            self.stopped_since = None
            self.park_anchor = None
            return
        if self.stopped_since is None:
            self.stopped_since = now
            self.park_anchor = pose
        if now-self.stopped_since >= self.settings["standstill_s"]:
            self.finish("parked", "Parking bay, perpendicular reverse entry and standstill verified.",
                        estimated_position_error_m=position, estimated_heading_error_deg=heading,
                        observed_free_fraction=observed, target_odom=[self.target.x, self.target.y, self.target.yaw])

    def tick(self):
        now = self.now()
        if self.complete:
            self.publish()
            return
        self.log_sample(now)
        if self.guard == "chassis_contact":
            self.finish("failed", self.guard)
            return
        if self.epoch is not None and now-self.epoch >= self.settings["mission_timeout_s"]:
            self.finish("failed", "mission_timeout")
            return
        if (now <= 0 or self.odom is None or not 0 <= now-stamp_seconds(self.odom.header.stamp) < 0.34
                or not self.world.has_fresh_slam_map(now)
                or not self.world.has_fresh_scans(now) or not self.client.server_is_ready()):
            if self.follower and self.paused_since is None:
                self.paused_since = now
            self.publish()
            return
        pose = from_pose(self.odom.pose.pose)
        if self.exploration:
            if not self.update_exploration_alignment(pose, now):
                if self.follower and self.paused_since is None:
                    self.paused_since = now
                return
            alignment = self.navigation_alignment
        else:
            try:
                alignment = self.map_alignment()
            except (TransformException, RuntimeError):
                self.navigation_alignment = None
                if self.follower and self.paused_since is None:
                    self.paused_since = now
                self.publish()
                return
        if self.paused_since is not None:
            if self.last_motion is not None:
                self.last_motion += max(0.0, now-self.paused_since)
            self.paused_since = None
        self.navigation_alignment = alignment
        if self.epoch is None:
            self.epoch = now
            if self.exploration:
                self.event("exploration_started", prior_map=False, predefined_route=False,
                           policy="shared_observed_map")
            self.transition("choosing", "Laser, near-ground sensors, SLAM and planner are ready.")
        speed = self.odom.twist.twist.linear.x
        if self.bays.pending_bay is not None:
            self.confirm_exploration_bay(pose, speed, now)
            return
        if self.follower:
            self.drive(pose, speed, now)
            return
        self.publish()
        if self.phase == "verifying_park":
            self.validate_park(pose, speed, now)
        elif self.phase == "holding_parking":
            self.recheck_committed_parking(pose, speed, now)
        elif self.plan:
            if now-self.plan[1] > 8.0:
                self.plan_failed("planner_timeout")
        elif now >= self.next_choice and abs(speed) <= 0.035:
            self.choose(pose, now, alignment)

    def update_exploration_alignment(self, pose, now):
        try:
            slam_alignment = self.map_alignment()
        except (TransformException, RuntimeError):
            self.navigation_alignment = None
            self.publish()
            return False
        self.world.slam_alignment = slam_alignment
        self.prepare_online_localization(pose, now, slam_alignment)
        ready, events = self.world.update_alignment(pose, now, slam_alignment)
        for name, fields in events:
            self.event(name, **fields)
        if not ready and self.kind == "parking" and (self.follower or self.phase == "verifying_park"):
            self.publish()
            if now-self.world.localized_at > self.settings["obstacle_wait_s"]:
                self.replan(pose, now, "parking_localization_lost")
            return False
        return True

    def save_map(self, grid, basename="parking_map"):
        if grid:
            image = np.full(grid.odds.shape, 205, dtype=np.uint8)
            image[grid.free], image[grid.occupied] = 254, 0
            (self.output/f"{basename}.pgm").write_bytes(
                f"P5\n{grid.width} {grid.height}\n255\n".encode()+image[::-1].tobytes())
            (self.output/f"{basename}.yaml").write_text(
                f"image: {basename}.pgm\nresolution: {grid.resolution}\n"
                f"origin: [{grid.origin[0]*grid.resolution}, {grid.origin[1]*grid.resolution}, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")

    def finish(self, state, reason, **metrics):
        self.publish()
        self.cancel_plan()
        self.complete = True
        self.transition(state, reason)
        grid = self.snapshot(self.now())
        self.save_map(grid)
        result = {"status": state, "reason": reason, "sim_s": self.now(), **metrics}
        if self.exploration:
            result.update(course_mode="explore")
        temporary = self.output/"result.json.tmp"
        temporary.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        temporary.replace(self.output/"result.json")

    def close(self):
        if self.map_worker is not None:
            self.map_worker.shutdown(wait=True, cancel_futures=True)
        if not self.complete:
            self.finish("interrupted", "launch_stopped_before_completion")
        self.samples_file.close()
        self.events_file.close()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ParkingMission()
    try:
        spin_until_stopped(node)
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
