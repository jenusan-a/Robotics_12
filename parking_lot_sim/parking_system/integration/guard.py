"""Final motion authorization node: ROS I/O wrapper around WP6 GuardPolicy."""

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .. import PROJECT_ROOT
from ..wp5_mapping.occupancy import scan_rays
from ..wp6_control.guard import GuardPolicy
from .ros_io import SCAN_TOPICS, from_pose, scan_pose, spin_until_stopped, stamp_seconds, twist


class ParkingGuard(Node):
    def __init__(self):
        super().__init__("parking_motion_guard", parameter_overrides=[Parameter("use_sim_time", value=True)])
        config = PROJECT_ROOT/"config"
        settings = json.loads((config/"parking.json").read_text())
        robot = json.loads((config/"limo.json").read_text())
        self.policy = GuardPolicy.from_configs(settings, robot)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.raw = self.odom = None
        self.raw_time = -math.inf
        self.pending_scans = {}
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/parking/guard",
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, "/parking/requested_cmd", self.on_command, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Contacts, "/bumper_contacts", self.on_contact, qos_profile_sensor_data)
        for topic in SCAN_TOPICS:
            self.create_subscription(LaserScan, topic, lambda msg, t=topic: self.on_scan(t, msg),
                                     qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    @property
    def status(self):
        return self.policy.status

    @property
    def issued(self):
        return self.policy.issued

    @issued.setter
    def issued(self, value):
        self.policy.issued = value

    @property
    def issued_curve(self):
        return self.policy.issued_curve

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_odom(self, msg):
        self.odom = msg

    def on_command(self, msg):
        self.raw, self.raw_time = msg, self.now()

    def on_contact(self, msg):
        if msg.contacts:
            self._apply(self.policy.record_contact())

    def on_scan(self, topic, msg):
        if msg.ranges and sum(n >= msg.range_min for n in msg.ranges) >= 0.65*len(msg.ranges):
            self.pending_scans[topic] = msg

    def _drain_scans(self, now):
        for topic, scan in list(self.pending_scans.items()):
            age = now-stamp_seconds(scan.header.stamp)
            if age > 0.4:
                del self.pending_scans[topic]
                continue
            pose = scan_pose(self.buffer, scan)
            if pose is not None:
                points = [(x, y) for x, y, hit in scan_rays(scan, pose, 10.0) if hit]
                hits = np.asarray(points, dtype=float).reshape(-1, 2)
                self.policy.record_scan(topic, now-age, hits, track_moving=(topic == SCAN_TOPICS[0]))
                del self.pending_scans[topic]

    def _apply(self, decision):
        self.publisher.publish(twist(decision.v, decision.w))
        if decision.changed:
            self.status_pub.publish(String(data=decision.status))
        if decision.warn:
            self.get_logger().warning(f"Motion stopped: {decision.status}")

    def tick(self):
        now = self.now()
        raw_cmd = (self.raw.linear.x, self.raw.angular.z) if self.raw is not None else None
        odom_pose = from_pose(self.odom.pose.pose) if self.odom is not None else None
        actual = self.odom.twist.twist if self.odom is not None else None
        odom_stamp = stamp_seconds(self.odom.header.stamp) if self.odom is not None else -math.inf
        decision = self.policy.step(
            now, raw_cmd, self.raw_time, odom_pose,
            actual.linear.x if actual is not None else 0.0,
            actual.angular.z if actual is not None else 0.0,
            odom_stamp, drain_scans=self._drain_scans, required_topics=SCAN_TOPICS,
        )
        self._apply(decision)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ParkingGuard()
    try:
        spin_until_stopped(node)
    finally:
        node.publisher.publish(twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
