"""Short observation and recovery manoeuvres through observed free space."""

import math

from ..common.geometry import distance, inverse, motion, transform
from .swept_path import audit_path, split_path


def retreat_path(trace, current, radius=2.6):
    points = [current]
    for past in reversed(trace):
        if distance(points[-1], past) > 0.08:
            points.append(past)
        if distance(past, current) > radius:
            break
    if len(points) < 5 or distance(points[-1], current) < 0.85:
        return None
    try:
        legs = split_path(points)
    except ValueError:
        return None
    if legs and distance(legs[0][1][0], legs[0][1][-1]) >= 0.85:
        return legs[:1]
    return None

def observation_maneuver(grid, pose, footprint, min_radius, visited, *, directions=(-1, 1), margin=0.02,
                         exit_margin=0.25, exclude_recent=False):
    """Last-resort, short bounded-curvature move into directly observed space."""
    candidates = []
    for direction in directions:
        for curvature in (0.0, -1/min_radius, 1/min_radius):
            for travel in (1.4, 2.3):
                samples = math.ceil(travel/0.12)
                points = [motion(pose, direction*travel*i/samples, curvature) for i in range(samples+1)]
                end = points[-1]
                if exclude_recent and any(distance(end, old) < 0.8 for old in visited):
                    continue
                obstacle, observed = grid.area(end, footprint.bounds(exit_margin))
                if obstacle or observed < 0.95:
                    continue
                legs = [(direction, points)]
                if audit_path(grid, legs, footprint, margin, strict=True):
                    continue
                revisit = sum(max(0, 1-distance(end, previous)/2.6) for previous in visited[-12:])
                score = observed+0.18*travel+(0.12 if direction == -1 else 0)-revisit
                candidates.append((score, legs))
    return max(candidates, key=lambda item: item[0])[1] if candidates else None

def parking_observation_path(grid, pose, entrance, footprint, radius):
    """Return a short reverse path and its forward exit, both outside the entrance."""
    frame = inverse((entrance.x, entrance.y, entrance.yaw))
    start = transform(pose, frame)
    back, front, width = footprint.bounds()
    for curvature in (-1/radius, 1/radius):
        points = [motion(pose, -0.1*i, curvature) for i in range(14)]
        local = [transform(point, frame) for point in points]
        if start.x-local[-1].x < 0.10:
            continue
        rear_edges = [point.x+min(back*math.cos(point.yaw), front*math.cos(point.yaw))
                      -width*abs(math.sin(point.yaw)) for point in local]
        if min(rear_edges) < 0.30:
            continue
        legs = [(-1, points), (1, list(reversed(points)))]
        if audit_path(grid, legs, footprint, 0.20, strict=True) is None:
            return legs
    return None
