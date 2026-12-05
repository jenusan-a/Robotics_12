import math

import numpy as np


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def yaw_of(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def transform_pose(buffer, target, source, at):
    t = buffer.lookup_transform(target, source, at).transform
    return (t.translation.x, t.translation.y, yaw_of(t.rotation))


def pose_tuple(pose):
    return (pose.position.x, pose.position.y, yaw_of(pose.orientation))


def scan_points(scan, sensor_pose):
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges))*scan.angle_increment
    ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
    a = angles[ok] + sensor_pose[2]
    r = ranges[ok]
    return np.column_stack((sensor_pose[0] + r*np.cos(a), sensor_pose[1] + r*np.sin(a)))
