"""Splitting paths into gear legs and auditing the swept footprint."""

import math

from ..common.geometry import Point, distance, wrap


def split_path(points):
    """Recover motion direction from the signed displacement versus body heading."""
    legs = []
    for a, b in zip(points, points[1:]):
        length = distance(a, b)
        if length < 1e-5:
            continue
        heading = a.yaw+wrap(b.yaw-a.yaw)/2
        dot = (b.x-a.x)*math.cos(heading)+(b.y-a.y)*math.sin(heading)
        if abs(dot) < 0.45*length:
            raise ValueError("Planner path requires lateral motion")
        direction = 1 if dot > 0 else -1
        if not legs or legs[-1][0] != direction:
            legs.append((direction, [a]))
        legs[-1][1].append(b)
    return legs

def audit_path(grid, legs, footprint, margin, strict=False):
    """Check between path vertices, adding a bound on corner travel between samples."""
    return audit_path_detail(grid, legs, footprint, margin, strict)[0]

def audit_path_detail(grid, legs, footprint, margin, strict=False):
    max_radius = math.hypot(max(abs(footprint.back), footprint.front), footprint.half_width)
    for _, points in legs:
        for a, b in zip(points, points[1:]):
            dyaw = wrap(b.yaw-a.yaw)
            travel = distance(a, b)+max_radius*abs(dyaw)
            steps = max(1, math.ceil(travel/0.15))
            padded = footprint.bounds(margin+travel/(2*steps))
            for i in range(steps+1):
                t = i/steps
                sample = Point(a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), a.yaw+t*dyaw, 0)
                obstacle, observed = grid.area(sample, padded)
                if obstacle:
                    return "occupied_sweep", sample
                if strict and observed < 0.88:
                    return "unobserved_sweep", sample
    return None, None
