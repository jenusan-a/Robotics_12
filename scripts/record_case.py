#!/usr/bin/env python3
"""Drive straight past a test bay and record a bag into results/bags/<case>/.

Run with the case world up, e.g. bash run_sim.sh world:=worlds/cases/s2/worlds/parking_lot.sdf case:=s2 gui:=false
then: python3 scripts/record_case.py s2 [distance_m]
"""
import math
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp1_simulation.ros_io import pose_tuple

TOPICS = ["/scan", "/scan_low_front", "/scan_low_rear", "/odom", "/tf", "/tf_static", "/parking/evaluation_pose"]
SPEED_M_S = 1.0


class Driver(Node):
    def __init__(self):
        super().__init__("case_recorder")
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.start = self.pose = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_odom(self, msg):
        self.pose = pose_tuple(msg.pose.pose)
        self.start = self.start or self.pose

    def travelled(self):
        return math.dist(self.pose[:2], self.start[:2]) if self.pose else 0.0

    def drive(self, speed, seconds=None, until_m=None):
        cmd = Twist()
        cmd.linear.x = speed
        end = time.monotonic() + (seconds or 60.0)
        while time.monotonic() < end and (until_m is None or self.travelled() < until_m):
            self.cmd.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    case, distance = sys.argv[1].lower(), float(sys.argv[2]) if len(sys.argv) > 2 else 16.0
    out = Path(__file__).resolve().parents[1]/"results/bags"/case
    shutil.rmtree(out, ignore_errors=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Driver()
    bag = subprocess.Popen(["ros2", "bag", "record", "-o", str(out), *TOPICS])
    node.drive(0.0, seconds=3.0)                       # let the recorder subscribe
    node.drive(SPEED_M_S, until_m=distance)
    node.drive(0.0, seconds=2.0)
    bag.send_signal(signal.SIGINT)
    bag.wait()
    print(f"Drove {node.travelled():.1f} m. Bag: {out}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
