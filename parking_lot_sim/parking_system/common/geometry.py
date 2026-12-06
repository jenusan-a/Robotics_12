"""Planar poses and Ackermann kinematics."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Point:
    x: float
    y: float
    yaw: float
    curvature: float
    direction: int = 1

def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

def transform(point, origin):
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return Point(origin[0]+c*point.x-s*point.y,
                 origin[1]+s*point.x+c*point.y,
                 wrap(point.yaw+origin[2]), point.curvature, point.direction)

def route_lengths(points):
    lengths = [0.0]
    for a, b in zip(points, points[1:]):
        lengths.append(lengths[-1]+math.hypot(b.x-a.x, b.y-a.y))
    return lengths

def inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return -c*x-s*y, s*x-c*y, -yaw

def distance(a, b):
    return math.hypot(a.x-b.x, a.y-b.y)

def motion(pose, length, curvature):
    """Constant curvature propagation with signed travel distance at the rear axle."""
    angle = pose.yaw+length*curvature
    if abs(curvature) < 1e-7:
        return Point(pose.x+length*math.cos(pose.yaw), pose.y+length*math.sin(pose.yaw),
                     angle, curvature)
    return Point(pose.x+(math.sin(angle)-math.sin(pose.yaw))/curvature,
                 pose.y+(math.cos(pose.yaw)-math.cos(angle))/curvature, wrap(angle), curvature)

def points_in_box(points, pose, bounds):
    return bool(np.any(in_box(points, pose, bounds)))

def in_box(points, pose, bounds):
    back, front, width = bounds
    x, y = points[:, 0]-pose.x, points[:, 1]-pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    longitudinal, lateral = c*x+s*y, -s*x+c*y
    return (back <= longitudinal) & (longitudinal <= front) & (np.abs(lateral) <= width)


def aligned_aisle(yaw, vote):
    """Snap a heading to the nearest axis of the aisle direction vote (row_axis_vote)."""
    if abs(vote) < 1.0:
        return yaw
    axis = math.atan2(vote.imag, vote.real)/4
    return wrap(axis+round((yaw-axis)/(math.pi/2))*math.pi/2)
