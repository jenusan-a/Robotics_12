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
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.ros_io import transform_pose
from parking_system.wp5_mapping.log_odds import LogOddsMapper

SCANS = ("/scan", "/scan_low_front", "/scan_low_rear")
FRAME, BASE = "odom", "rear_axle"


def integrate_scan(mapper, buffer, scan, timeout=Duration()):
    """Add a LaserScan at its stamp's rear-axle pose; False if TF has no pose for that time."""
    at = Time.from_msg(scan.header.stamp)
    if scan.header.frame_id not in mapper.layer or not buffer.can_transform(FRAME, BASE, at, timeout):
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
    def __init__(self):
        super().__init__("parking_mapper")
        self.mapper = LogOddsMapper()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=True)
        self.stamp, self.used, self.skipped = None, 0, 0
        for topic in SCANS:
            self.create_subscription(LaserScan, topic, self.on_scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, "/parking/grid", latched)
        self.create_timer(1.0, self.publish)

    def on_scan(self, scan):
        if integrate_scan(self.mapper, self.buffer, scan, Duration(seconds=0.2)):
            self.used, self.stamp = self.used + 1, scan.header.stamp
        else:
            self.skipped += 1

    def publish(self):
        if self.stamp is not None:
            self.pub.publish(grid_msg(self.mapper, self.stamp))
            self.get_logger().info(f"{self.used} scans mapped, {self.skipped} skipped", throttle_duration_sec=10.0)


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
