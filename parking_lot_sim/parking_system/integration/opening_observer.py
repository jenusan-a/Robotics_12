"""Measure observed openings for experiment logs and RViz."""

import json

import numpy as np
import rclpy
from geometry_msgs.msg import Point as RosPoint
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from ..common.geometry import distance, Point, transform, wrap
from ..common.vehicle import Footprint
from ..wp2_space_assessment.assessment import measure_opening
from ..wp2_space_assessment.candidates import observed_openings
from ..wp3_manoeuvre.swept_path import audit_path
from ..wp5_mapping.occupancy import OccupancySnapshot
from .ros_io import from_pose, spin_until_stopped, stamp_seconds
from .. import PROJECT_ROOT


REJECTION_RESULTS = {"entrance_too_narrow", "perpendicular_footprints_blocked", "straight_reverse_probes_blocked"}


class ExperimentRejectionDisplay(Node):
    def __init__(self):
        super().__init__("parking_opening_observer", parameter_overrides=[Parameter("use_sim_time", value=True)])
        config = PROJECT_ROOT/"config"
        self.footprint = Footprint.from_robot(json.loads((config/"limo.json").read_text()))
        self.margin = json.loads((config/"parking.json").read_text())["parking_clearance_m"]
        self.odom = self.map = None
        self.recorded = []
        self.marker_id = 0
        self.markers = self.create_publisher(MarkerArray, "/parking/experiment_rejection_markers", 3)
        self.measurements = self.create_publisher(String, "/parking/opening_measurements", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/parking/planning_map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.1, self.check_openings)

    def on_odom(self, message):
        self.odom = message

    def on_map(self, message):
        self.map = message

    def check_openings(self):
        if self.map is None or self.odom is None:
            return
        twist = self.odom.twist.twist
        if twist.linear.x < 0.15 or abs(twist.angular.z) > 0.15:
            return
        now = self.get_clock().now().nanoseconds*1e-9
        if not 0 <= now-stamp_seconds(self.map.header.stamp) < 0.8:
            return
        if not 0 <= now-stamp_seconds(self.odom.header.stamp) < 0.35:
            return
        info = self.map.info
        origin = (round(info.origin.position.x/info.resolution), round(info.origin.position.y/info.resolution))
        costs = np.asarray(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        odds = np.where(costs == 0, -8, np.where(costs >= 65, 8, 0)).astype(np.int8)
        grid = OccupancySnapshot(info.resolution, origin, odds, costs >= 0)
        pose = from_pose(self.odom.pose.pose)
        for mouth, width in observed_openings(grid, pose, pose.yaw):
            result, evidence = measure_opening(grid, mouth, width, self.footprint, self.margin, audit=audit_path)
            if any(previous == result and distance(old, mouth) < 1.5 and abs(wrap(old.yaw-mouth.yaw)) < 0.35
                   for old, previous in self.recorded):
                continue
            self.recorded.append((mouth, result))
            self.measurements.publish(String(data=json.dumps({
                "measured_sim_s": now, "mouth_odom": [mouth.x, mouth.y, mouth.yaw],
                "result": result, "observed_width_m": width, **evidence})))
            if result in REJECTION_RESULTS:
                self.show_rejection(mouth, width, result)

    def show_rejection(self, mouth, width, result):
        depth = 0.65 if result == "entrance_too_narrow" else self.footprint.front-self.footprint.back+0.88
        frame = (mouth.x, mouth.y, mouth.yaw)
        corners = [transform(Point(x, y, 0, 0), frame)
                   for x, y in ((0, -width/2), (0, width/2), (-depth, width/2), (-depth, -width/2))]
        markers = []
        for kind in (Marker.LINE_STRIP, Marker.TRIANGLE_LIST):
            marker = Marker()
            marker.header.frame_id = self.map.header.frame_id
            marker.header.stamp = self.map.header.stamp
            marker.ns, marker.id = "measured_opening_rejection", self.marker_id
            self.marker_id += 1
            marker.type, marker.action = kind, Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.26, 0.12
            marker.lifetime.sec = 10
            if kind == Marker.LINE_STRIP:
                marker.scale.x = 0.15
                marker.color.a = 1.0
                order, height = (0, 1, 2, 3, 0), 0.24
            else:
                marker.scale.x = marker.scale.y = marker.scale.z = 1.0
                marker.color.a = 0.26
                order, height = (0, 1, 2, 0, 2, 3), 0.23
            marker.points = [RosPoint(x=corners[i].x, y=corners[i].y, z=height) for i in order]
            markers.append(marker)
        self.markers.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = ExperimentRejectionDisplay()
    try:
        spin_until_stopped(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
