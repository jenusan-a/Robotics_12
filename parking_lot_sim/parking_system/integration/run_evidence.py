"""Write mission telemetry and run artefacts using the evaluator's file formats."""

import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path

import numpy as np

from ..common.geometry import transform
from .ros_io import from_pose, stamp_seconds


class RunEvidence:
    def __init__(self, output_root, run_directory=""):
        # The launch file may pick the directory so ground_truth.csv sits beside run.csv.
        name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.output = Path(run_directory or Path(output_root)/name)
        self.output.mkdir(parents=True, exist_ok=True)
        self.samples_file = (self.output/"run.csv").open("w", newline="", encoding="utf-8")
        self.samples = csv.writer(self.samples_file)
        self.samples.writerow(("sim_s", "phase", "guard", "odom_x", "odom_y", "odom_heading",
                               "odom_v", "odom_yaw_rate", "request_v", "request_yaw_rate",
                               "final_v", "final_yaw_rate", "steering_left", "steering_right",
                               "imu_yaw_rate", "world_rear_x", "world_rear_y", "world_heading",
                               "odom_stamp_s", "joint_stamp_s", "imu_stamp_s", "world_stamp_s",
                               "navigation_source", "nav_map_x", "nav_map_y", "nav_map_heading",
                               "mission_frame", "mission_x", "mission_y", "mission_heading"))
        self.events_file = (self.output/"decisions.jsonl").open("w", encoding="utf-8")
        self.last_sample = -math.inf

    def event(self, now, event, /, **values):
        record = {"sim_s": round(now, 3), "event": event, **values}
        self.events_file.write(json.dumps(record, allow_nan=False)+"\n")
        self.events_file.flush()

    def log_sample(self, now, odometry, *, phase, guard, requested, final_command, joint_states, imu,
                   navigation_alignment, using_particle_pose,
                   mission_frame="odom", mission_alignment=(0.0, 0.0, 0.0)):
        if not odometry or now-self.last_sample < 0.2:
            return
        self.last_sample = now
        odom = from_pose(odometry.pose.pose)
        odom_twist = odometry.twist.twist
        navigation = (transform(odom, navigation_alignment)
                      if navigation_alignment is not None else None)
        # The pose the mission tracks and stores targets in, in its own frame.
        mission = transform(odom, mission_alignment) if mission_alignment is not None else None
        source = ("particle_filter" if using_particle_pose else "slam_toolbox") if navigation else None
        joints = dict(zip(joint_states.name, joint_states.position)) if joint_states else {}
        self.samples.writerow((round(now, 3), phase, guard, odom.x, odom.y, odom.yaw,
                               odom_twist.linear.x, odom_twist.angular.z, *requested,
                               final_command.linear.x if final_command else None,
                               final_command.angular.z if final_command else None,
                               joints.get("front_left_steering_joint"), joints.get("front_right_steering_joint"),
                               imu.angular_velocity.z if imu else None,
                               # World pose stays empty; the evaluator joins ground_truth.csv after the run.
                               None, None, None,
                               stamp_seconds(odometry.header.stamp),
                               stamp_seconds(joint_states.header.stamp) if joint_states else None,
                               stamp_seconds(imu.header.stamp) if imu else None,
                               None, source,
                               navigation.x if navigation else None, navigation.y if navigation else None,
                               navigation.yaw if navigation else None, mission_frame,
                               mission.x if mission else None, mission.y if mission else None,
                               mission.yaw if mission else None))
        self.samples_file.flush()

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

    def write_result(self, result):
        temporary = self.output/"result.json.tmp"
        temporary.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        temporary.replace(self.output/"result.json")

    def close(self):
        self.samples_file.close()
        self.events_file.close()
