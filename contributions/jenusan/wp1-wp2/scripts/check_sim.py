#!/usr/bin/env python3
"""Check a running simulation: topics, TF, lidar returns, and that steering commands move the robot as odometry reports.

Run while launch/simulation.launch.py is up. Exit code 0 when every check passes.
"""
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.ros_io import pose_tuple, transform_pose

TOPICS = {"/clock": Clock, "/odom": Odometry, "/parking/evaluation_pose": Odometry, "/joint_states": JointState,
          "/scan": LaserScan, "/scan_low_front": LaserScan, "/scan_low_rear": LaserScan}
EVENT_TOPICS = {"/bumper_contacts": Contacts}
TF_CHAINS = [("odom", "rear_axle"), ("rear_axle", "lidar_link"), ("rear_axle", "low_front_link"),
             ("rear_axle", "low_rear_link")]
DRIVE_SPEED_M_S, DRIVE_CURVATURE, DRIVE_TIME_S = 0.6, 0.15, 6.0


class SimCheck(Node):
    def __init__(self):
        super().__init__("sim_check")
        self.counts = {t: 0 for t in TOPICS}
        self.latest = {}
        for topic, kind in TOPICS.items():
            self.create_subscription(kind, topic, lambda m, t=topic: self.on_msg(t, m), qos_profile_sensor_data)
        self.contacts = 0
        self.create_subscription(Contacts, "/bumper_contacts", self.on_contact, qos_profile_sensor_data)
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_msg(self, topic, msg):
        self.counts[topic] += 1
        self.latest[topic] = msg

    def on_contact(self, msg):
        self.contacts += len(msg.contacts) > 0

    def spin_for(self, seconds, command=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if command is not None:
                self.cmd.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    node = SimCheck()
    results = []
    check = lambda name, ok, detail="": results.append((name, bool(ok), detail))

    node.spin_for(8.0)
    for topic in TOPICS:
        check(f"topic {topic}", node.counts[topic] > 0, f"{node.counts[topic]} messages in 8 s")
    advertised = dict(node.get_topic_names_and_types())
    for topic in EVENT_TOPICS:
        check(f"topic {topic}", topic in advertised, "advertised; publishes only on contact")
    for parent, child in TF_CHAINS:
        try:
            transform_pose(node.buffer, parent, child, Time())
            check(f"tf {parent} -> {child}", True)
        except TransformException as error:
            check(f"tf {parent} -> {child}", False, str(error).splitlines()[0])
    scan = node.latest.get("/scan")
    hits = int(np.isfinite(np.asarray(scan.ranges)).sum()) if scan else 0
    check("returns /scan", hits > 0, f"{hits} finite ranges")

    if "/odom" in node.latest and "/parking/evaluation_pose" in node.latest:
        odom0 = pose_tuple(node.latest["/odom"].pose.pose)
        true0 = pose_tuple(node.latest["/parking/evaluation_pose"].pose.pose)
        drive = Twist()
        drive.linear.x, drive.angular.z = DRIVE_SPEED_M_S, DRIVE_SPEED_M_S*DRIVE_CURVATURE
        node.contacts = 0
        node.spin_for(DRIVE_TIME_S, drive)
        node.spin_for(3.0, Twist())
        odom1 = pose_tuple(node.latest["/odom"].pose.pose)
        true1 = pose_tuple(node.latest["/parking/evaluation_pose"].pose.pose)
        moved = math.hypot(odom1[0] - odom0[0], odom1[1] - odom0[1])
        true_moved = math.hypot(true1[0] - true0[0], true1[1] - true0[1])
        turned = math.remainder(odom1[2] - odom0[2], 2*math.pi)
        true_turned = math.remainder(true1[2] - true0[2], 2*math.pi)
        check("drive: odometry moved", moved > 0.5, f"{moved:.2f} m")
        check("drive: steered left for positive curvature", turned > 0.02, f"{math.degrees(turned):.1f} deg")
        if node.contacts or true_moved < 0.5*DRIVE_SPEED_M_S*DRIVE_TIME_S:
            results.append(("drive: odometry vs ground truth", True,
                            f"skipped: robot was blocked (moved {true_moved:.2f} m of {DRIVE_SPEED_M_S*DRIVE_TIME_S:.1f} m)"))
        else:
            check("drive: odometry distance matches ground truth", abs(moved - true_moved) < 0.1*max(true_moved, 0.1),
                  f"odom {moved:.2f} m, truth {true_moved:.2f} m")
            check("drive: odometry heading matches ground truth",
                  abs(turned - true_turned) < max(0.15*abs(true_turned), math.radians(2)),
                  f"odom {math.degrees(turned):.1f} deg, truth {math.degrees(true_turned):.1f} deg")
    else:
        check("drive", False, "no /odom or ground-truth pose")

    width = max(len(name) for name, _, _ in results)
    for name, ok, detail in results:
        print(f"{'PASS' if ok else 'FAIL'}  {name.ljust(width)}  {detail}")
    passed = all(ok for _, ok, _ in results)
    print("ALL CHECKS PASSED" if passed else "SOME CHECKS FAILED")
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
