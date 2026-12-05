"""Reverse perpendicular entries built from straights and minimum-radius arcs."""

import math

import numpy as np

from ..common.geometry import Point, distance, motion, wrap
from .swept_path import audit_path


def reverse_entries(grid, target, footprint, radius, margin):
    """Build short feasible reverse entries back from an already observed final pose."""
    for offset in (0.0, 0.6, 1.2):
        for straight in (1.2, 1.75, 0.7):
            throat = motion(target, straight, 0)
            for side in (-1, 1):
                turn_radius = radius+offset
                arc = math.pi*turn_radius/2
                curvature = side/turn_radius
                forward = [motion(target, length, 0) for length in np.linspace(0, straight, 5)]
                forward.extend(motion(throat, length, curvature)
                               for length in np.linspace(0, arc, math.ceil(arc/0.16)+1)[1:])
                # Leave room to absorb the approach's stop and heading error before turning.
                arc_end = forward[-1]
                forward.extend(motion(arc_end, length, 0) for length in np.linspace(0.15, 0.90, 6))
                points = list(reversed(forward))
                if audit_path(grid, [(-1, points)], footprint, margin, strict=True) is None:
                    yield points

def reverse_connections(pose, target, radius):
    """Connect the measured rear axle to the stop pose without changing gear."""
    turn = wrap(target.yaw-pose.yaw)
    start_axis = np.array([math.cos(pose.yaw), math.sin(pose.yaw)])
    end_axis = np.array([math.cos(target.yaw), math.sin(target.yaw)])
    start = np.array([pose.x, pose.y])
    end = np.array([target.x, target.y])
    if abs(turn) > 0.35:
        axes = np.column_stack((start_axis, end_axis))
        if abs(np.linalg.det(axes)) < 0.15:
            return
        for offset in (0.50, 0.25, 0.0):
            curve = -math.copysign(1/(radius+offset), turn)
            arc = abs(turn/curve)
            arc_end = motion(pose, -arc, curve)
            lead, tail = np.linalg.solve(axes, np.array([arc_end.x, arc_end.y])-end)
            if min(lead, tail) < 0:
                continue
            points = [pose]
            for length, curvature in ((lead, 0), (arc, curve), (tail, 0)):
                origin = points[-1]
                points.extend(motion(origin, -ds, curvature)
                              for ds in np.linspace(0, length, math.ceil(length/0.10)+1)[1:])
            yield points
        return

    length = distance(pose, target)
    if length < 0.10 or (end-start) @ end_axis >= 0:
        return
    # A cubic with reverse tangents permits small lateral corrections on a straight.
    for scale in (1.0, 0.8, 1.2):
        b = -length*scale*start_axis
        c = 3*(end-start)-2*b+length*scale*end_axis
        d = -2*(end-start)+b-length*scale*end_axis
        t = np.linspace(0, 1, 2*math.ceil(length/0.10)+1)[:, None]
        position = start+t*(b+t*(c+t*d))
        tangent = b+t*(2*c+3*t*d)
        accel = 2*c+6*t*d
        speed = np.linalg.norm(tangent, axis=1)
        if np.any(tangent @ end_axis >= -0.05):
            continue
        curvature = (tangent[:, 1]*accel[:, 0]-tangent[:, 0]*accel[:, 1])/speed**3
        if np.max(np.abs(curvature)) <= 1/radius:
            yield [Point(x, y, math.atan2(-dy, -dx), k)
                   for (x, y), (dx, dy), k in zip(position, tangent, curvature)]

def analytical_parking(grid, pose, heading, footprint, excluded, min_radius, margin, *, survey_trace=(),
                       in_window=None, score_bay):
    """Try direct bounded-curvature reverse arcs with an optional straight insertion.

    `score_bay` judges whether a target is a usable bay (WP2 slot_score), supplied by the caller.
    """
    if abs(wrap(pose.yaw-heading)) > (0.60 if in_window else 0.35):
        return
    offsets = (0, 0.35, 0.75, 1.05, 1.40, 1.75, 2.10, 2.45, 2.80) if in_window else (0, 0.35, 0.75)
    insertions = (0.72, 1.0, 1.26, 1.52, 0.38, 0.0) if in_window else (0.38, 0.72, 0.0, 1.08)
    for offset in offsets:
        radius = min_radius+offset
        for side in (1, -1):
            goal_yaw = wrap(heading-side*math.pi/2)
            delta = wrap(goal_yaw-pose.yaw)
            length = abs(delta)*radius
            curvature = -delta/length
            samples = math.ceil(length/0.13)
            arc = [motion(pose, -length*i/samples, curvature) for i in range(samples+1)]
            for insertion in insertions:
                goal = motion(arc[-1], -insertion, 0)
                if in_window and not in_window(goal):
                    continue
                if any(distance(goal, past) < 0.55 for past in excluded):
                    continue
                score = score_bay(grid, goal, footprint, margin, survey_trace)
                if score is None:
                    continue
                divisions = math.ceil(insertion/0.13)
                points = arc+[motion(arc[-1], -insertion*i/divisions, 0) for i in range(1, divisions+1)]
                yield goal, [(-1, points)], audit_path(grid, [(-1, points)], footprint, margin, strict=True)
