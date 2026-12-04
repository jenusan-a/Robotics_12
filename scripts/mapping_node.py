#!/usr/bin/env python3
"""Live layered occupancy grid from the three lidars, published on /parking/grid in the odom frame.

Run with the simulation up: python3 scripts/mapping_node.py
Each scan is placed at the rear-axle pose TF gives for its stamp. Never uses the evaluation pose.
"""
import math
from pathlib import Path
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.ros_io import transform_pose
from parking_system.wp5_mapping.log_odds import LogOddsMapper

SCANS = ("/scan", "/scan_low_front", "/scan_low_rear")
FRAME, BASE = "odom", "rear_axle"
MAX_AGE = Duration(seconds=1.0)


def integrate_scan(mapper, buffer, scan):
    """Add a LaserScan at its stamp's rear-axle pose; False if TF has no pose for that time yet."""
    at = Time.from_msg(scan.header.stamp)
    if scan.header.frame_id not in mapper.layer or not buffer.can_transform(FRAME, BASE, at):
        return False
    try:
        pose = transform_pose(buffer, FRAME, BASE, at)
    except TransformException:
        return False
    mapper.integrate(pose, scan.header.frame_id, scan.ranges, scan.angle_min, scan.angle_increment,
                     scan.range_min, scan.range_max)
    return True


def grid_msg(mapper, stamp):
    """OccupancyGrid uses Jen's convention already: -1 unknown, 0..100 occupancy, row-major from the origin."""
    msg = OccupancyGrid()
    msg.header.frame_id, msg.header.stamp = FRAME, stamp
    msg.info.resolution = float(mapper.resolution)
    msg.info.width, msg.info.height = mapper.width, mapper.height
    x, y, yaw = mapper.origin
    msg.info.origin.position.x, msg.info.origin.position.y = float(x), float(y)
    msg.info.origin.orientation.z, msg.info.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    msg.data = mapper.occupancy().astype(np.int8).ravel().tolist()
    return msg


class MappingNode(Node):
    """Scans are queued and mapped by a timer once TF reaches their stamp, so no callback ever blocks.

    Runs on Gazebo's /clock like the rest of the launch; the status timer uses the steady clock so the
    node still reports if /clock is missing.
    """

    def __init__(self):
        super().__init__("parking_mapper", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.mapper = LogOddsMapper()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending, self.stamp, self.used, self.dropped = [], None, 0, 0
        for topic in SCANS:
            self.create_subscription(LaserScan, topic, self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, "/parking/grid", latched)
        self.create_timer(0.05, self.process)
        self.create_timer(1.0, self.publish)
        self.create_timer(5.0, self.status, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Waiting for {', '.join(SCANS)} and TF {FRAME} -> {BASE}")

    def on_scan(self, scan):
        self.pending.append(scan)

    def process(self):
        now, waiting = self.get_clock().now(), []
        for scan in self.pending:
            if integrate_scan(self.mapper, self.buffer, scan):
                if not self.used:
                    self.get_logger().info(f"First scan mapped from {scan.header.frame_id}")
                self.used, self.stamp = self.used + 1, scan.header.stamp
            elif now - Time.from_msg(scan.header.stamp) > MAX_AGE:   # both sim time
                self.dropped += 1
            else:
                waiting.append(scan)
        self.pending = waiting

    def publish(self):
        if self.stamp is not None:
            self.pub.publish(grid_msg(self.mapper, self.stamp))

    def status(self):
        log = self.get_logger().info if self.used else self.get_logger().warn
        log(f"{self.used} scans mapped, {self.dropped} dropped without TF, {len(self.pending)} waiting")


def main():
    rclpy.init()
    node = MappingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
