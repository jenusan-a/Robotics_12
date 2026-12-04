"""Path following and speed profiles."""

from collections import deque
import math

from ..common.geometry import Point, distance, route_lengths, wrap


class PathFollower:
    """Track a prepared path in odom and stop at all direction changes."""

    def __init__(self, legs, *, survey_limits=None):
        self.legs = deque(legs)
        self.lengths = deque(route_lengths(points) for _, points in self.legs)
        self.survey_profiles = (deque(survey_speed_profile(points, *survey_limits) for _, points in self.legs)
                                if survey_limits else None)
        self.index = 0

    def update(self, pose, speed, cruise, braking, tight, curve_acceleration=0.26, speed_profile=None,
               *, inspection_approach=False, staging_approach=False, align_final=False):
        direction, points = self.legs[0]
        end = points[-1]
        nearest = min(range(max(0, self.index-1), min(len(points), self.index+18)),
                      key=lambda i: distance(pose, points[i]))
        if distance(pose, points[nearest]) > (0.52 if tight else 1.0):
            return "deviated", 0.0, 0.0, direction
        self.index = max(self.index, nearest)
        if speed_profile is not None:
            cruise = min(cruise, speed_profile[self.index])
        if self.survey_profiles is not None:
            cruise = min(cruise, self.survey_profiles[0][self.index])
        goal_error = distance(pose, end)
        yaw_error = abs(wrap(pose.yaw-end.yaw))
        final = len(self.legs) == 1
        threshold = (0.22 if final else 0.26 if staging_approach else 0.17) if tight else 0.28
        near_end = self.index >= len(points)-4
        within_goal = goal_error <= threshold
        if align_final and final and near_end:
            dx, dy = end.x-pose.x, end.y-pose.y
            c, s = math.cos(end.yaw), math.sin(end.yaw)
            depth_remaining = direction*(c*dx+s*dy)
            lateral_error = abs(-s*dx+c*dy)
            within_goal = -0.10 <= depth_remaining <= 0.12 and lateral_error <= 0.24
            if depth_remaining < -0.10:
                return "deviated", 0.0, 0.0, direction
        if within_goal and near_end:
            yaw_tolerance = 0.16 if tight else 0.42 if inspection_approach else 0.30
            if yaw_error > yaw_tolerance:
                return "deviated", 0.0, 0.0, direction
            if abs(speed) > 0.035:
                return "stopping", 0.0, 0.0, direction
            self.legs.popleft()
            self.lengths.popleft()
            if self.survey_profiles is not None:
                self.survey_profiles.popleft()
            self.index = 0
            return ("settled" if not self.legs else "shift"), 0.0, 0.0, direction
        lookahead = (0.95 if align_final or not tight else 0.60)+0.55*abs(speed)
        aligning = (align_final and final and goal_error < 1.45
                    and abs(wrap(points[self.index].yaw-end.yaw)) < 0.08)
        target = points[self.index]
        for target in points[self.index:]:
            if distance(pose, target) > lookahead:
                break
        if aligning or ((inspection_approach or staging_approach) and goal_error < lookahead):
            # Use the aisle tangent for steering while slowing to the original
            # stop point. Aiming straight at the last sample can induce yaw
            # overshoot when arriving off centre after a turn.
            tangent = direction*max(0.85 if aligning else 0.0, lookahead-goal_error)
            target = Point(end.x+tangent*math.cos(end.yaw), end.y+tangent*math.sin(end.yaw), end.yaw, 0)
        x, y = target.x-pose.x, target.y-pose.y
        forward = math.cos(pose.yaw)*x+math.sin(pose.yaw)*y
        lateral = -math.sin(pose.yaw)*x+math.cos(pose.yaw)*y
        if direction*forward < -0.12:
            return "deviated", 0.0, 0.0, direction
        curvature = 2*lateral/max(x*x+y*y, 0.12**2)
        if aligning:
            # As the last straight section gets shorter, give heading alignment
            # more weight than pointing at an increasingly close end sample.
            weight = max(0.0, min(0.8, (1.45-goal_error)/1.25))
            heading_curvature = direction*wrap(end.yaw-pose.yaw)/0.75
            curvature = (1-weight)*curvature+weight*heading_curvature
            cruise = min(cruise, 0.20 if goal_error < 0.60 else 0.27)
        remaining = distance(pose, points[self.index])
        remaining += self.lengths[0][-1]-self.lengths[0][self.index]
        approach = math.sqrt(2*braking*max(0.015, remaining-0.7*threshold))
        curve_speed = math.sqrt(curve_acceleration/max(abs(curvature), 0.02))
        velocity = direction*min(cruise, approach, curve_speed)
        return "drive", velocity, velocity*curvature, direction

def course_speed_profile(points, cruise, braking, curve_acceleration=0.20):
    """Reserve braking distance before the reference bends, including on long straightaways."""
    profile = [min(cruise, math.sqrt(curve_acceleration/max(abs(point.curvature), 0.02)))
               for point in points]
    for index in range(len(points)-2, -1, -1):
        interval = distance(points[index], points[index+1])
        profile[index] = min(profile[index], math.sqrt(profile[index+1]**2+2*braking*interval))
    return profile

def survey_speed_profile(points, cruise, braking, curve_acceleration=0.26):
    """Use yaw changes in Nav2 poses to reserve braking room before curves."""
    curvature = [0.0]*len(points)
    for i, (a, b) in enumerate(zip(points, points[1:])):
        length = distance(a, b)
        bend = abs(wrap(b.yaw-a.yaw))/max(length, 0.10)
        curvature[i] = max(curvature[i], bend)
        curvature[i+1] = max(curvature[i+1], bend)
    speeds = [min(cruise, math.sqrt(curve_acceleration/max(bend, 0.01))) for bend in curvature]
    speeds[-1] = min(speeds[-1], 0.14)
    for i in range(len(points)-2, -1, -1):
        step = distance(points[i], points[i+1])
        speeds[i] = min(speeds[i], math.sqrt(speeds[i+1]**2+2*braking*step))
    return speeds
