"""Exploration goals chosen from observed free space in the live map."""

import math

import numpy as np

from ..common.geometry import Point, aligned_aisle, distance, motion, transform, wrap


def survey_goals(grid, pose, footprint, visit_history, rejected, *, prefer_frontier=False, axis_vote=0j):
    """Prefer fresh, observed forward space; try turns and reversals if boxed in."""
    scored = []
    for radius in (8.0, 6.0, 4.5, 3.2):
        for bearing in (0, 10, -10, 20, -20, 42, -42, 55, -55, 70, -70, 100, -100, 150, -150, 180):
            angle = wrap(pose.yaw+math.radians(bearing))
            headings = (aligned_aisle(angle, axis_vote), angle) if prefer_frontier else (angle, pose.yaw)
            for heading in headings:
                goal = Point(pose.x+radius*math.cos(angle), pose.y+radius*math.sin(angle), heading, 0)
                if grid.at(goal) > -2 or any(distance(goal, p) < (1.25 if prefer_frontier else 0.75)
                                             and abs(wrap(goal.yaw-p.yaw)) < (0.65 if prefer_frontier else 0.3)
                                             for p in rejected):
                    continue
                occupied, free = grid.area(goal, footprint.bounds(0.10))
                if occupied or free < 0.88:
                    continue
                revisit = sum(max(0, 1-distance(goal, past)/3) for past in visit_history)
                score = (0.55*min(radius, 6.0)+free-(0.045 if prefer_frontier else 0.065)*abs(bearing)
                         -2*revisit-0.28*abs(wrap(heading-angle)))
                if prefer_frontier:
                    if not grid.has_ground_observation(goal):
                        continue
                    frame = (goal.x, goal.y, goal.yaw)
                    side_room = grid.area(goal, footprint.bounds(0.75))
                    if side_room[0]:
                        continue
                    # A wide continuation earns more than a dead-end pocket.
                    continuations = [grid.area(transform(Point(length, 0, 0, 0), frame), footprint.bounds(0.4))
                                     for length in (1.5, 3.0, 4.5)]
                    blocked = sum(hit for hit, _ in continuations)
                    free_ahead = min(free for _, free in continuations)
                    wide = [grid.area(transform(Point(length, 0, 0, 0), frame), footprint.bounds(1.55))
                            for length in (0.0, 2.0)]
                    observed = [grid.at(transform(Point(dx, dy, 0, 0), frame))
                                for dx, dy in ((4.0, 0), (3.5, 1.8), (3.5, -1.8))]
                    score += 1.6*side_room[1]+1.2*free_ahead-1.8*blocked
                    score += 1.35*sum(free for hit, free in wide if not hit)
                    score += 0.35*sum(value == 0 for value in observed)
                scored.append((score, goal))
    scored.sort(key=lambda item: item[0], reverse=True)
    return [goal for _, goal in scored]

def local_survey_path(grid, pose, footprint, radius, margin, axis_vote, visited, rejected, *, audit,
                      require_ground=False):
    """Score short forward arcs from observed free space and recent traversal.

    `audit` is the swept-path check (WP3 audit_path), supplied by the caller.
    """
    options = []
    bounds = footprint.bounds(margin+0.16)
    for fraction in (0, -0.22, 0.22, -0.5, 0.5, -0.76, 0.76, -1, 1):
        curvature = fraction/radius
        samples = [pose]
        for offset in np.arange(0.35, 8.06, 0.35):
            goal = motion(pose, offset, curvature)
            occupied, free = grid.area(goal, bounds)
            if occupied or (offset >= 1.05 and free < 0.78):
                break
            if require_ground and offset >= 1.05 and not grid.has_ground_observation(goal):
                break
            samples.append(Point(goal.x, goal.y, goal.yaw, curvature))
        end = samples[-1]
        length = 0.35*(len(samples)-1)
        if require_ground and grid.area(motion(end, 1.25, 0), footprint.bounds(margin+0.20))[0]:
            continue
        if length < 2.8 or any(distance(end, old) < 2.4
                               and abs(wrap(end.yaw-old.yaw)) < 0.8 for old in rejected):
            continue
        revisit = max((max(0, 1-distance(end, old)/2.6) for old in visited), default=0)
        aligned = abs(wrap(end.yaw-aligned_aisle(end.yaw, axis_vote)))
        back, front, width = footprint.bounds(margin)
        near = samples[-7::3]
        roomy = sum(not grid.area(point, (back, front, width+0.9))[0] for point in near)/len(near)
        merit = length-5.0*revisit-0.7*abs(fraction)-0.75*aligned+3.5*roomy
        options.append((merit, samples))
    for _, samples in sorted(options, key=lambda item: item[0], reverse=True):
        if audit(grid, [(1, samples)], footprint, margin) is None:
            return samples
    return None
