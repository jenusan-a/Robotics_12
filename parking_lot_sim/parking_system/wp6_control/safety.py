"""Stopping distances, moving-obstacle tracking and command limits."""

from collections import deque
import math

import numpy as np

from ..common.geometry import Point, distance, in_box, motion, points_in_box, wrap


class MovingReturns:
    """Estimate short-term motion of compact laser clusters in fixed odom coordinates."""

    def __init__(self, minimum_interval=0.15):
        self.tracks = []
        self.time = None
        self.minimum_interval = minimum_interval

    def update(self, hits, stamp):
        if self.time is not None and stamp-self.time < self.minimum_interval:
            return
        dt = stamp-self.time if self.time is not None else math.inf
        self.time = stamp
        groups = np.split(hits, np.where(np.linalg.norm(np.diff(hits, axis=0), axis=1) > 0.27)[0]+1)
        centers = [group.mean(axis=0) for group in groups if 3 <= len(group) <= 65
                   and 0.07 < np.linalg.norm(np.ptp(group, axis=0)) < 0.85]
        old = list(self.tracks) if dt < 0.6 else []
        tracks = []
        for center in centers:
            if old:
                nearest = min(range(len(old)),
                              key=lambda i: np.linalg.norm(center-old[i][0]-old[i][1]*dt))
                previous, previous_v, count = old[nearest]
                error = np.linalg.norm(center-previous-previous_v*dt)
                velocity = (center-previous)/dt
                if error < 0.35 and np.linalg.norm(velocity) < 2.6:
                    tracks.append((center, 0.6*previous_v+0.4*velocity, count+1))
                    old.pop(nearest)
                    continue
            tracks.append((center, np.zeros(2), 1))
        self.tracks = tracks

    def active(self, now):
        if self.time is None or not 0 <= now-self.time < 0.4:
            return None
        moving = [(center+v*(now-self.time), v) for center, v, count in self.tracks
                  if count >= 3 and 0.28 < np.linalg.norm(v) < 2.2]
        return np.asarray(moving, dtype=float).reshape(-1, 2, 2)

class MotionHistory:
    """Track fresh moving returns and check for recurring motion in a swept path."""

    def __init__(self, footprint, memory_seconds):
        self.footprint = footprint
        self.memory_seconds = memory_seconds
        self.last_scan = -math.inf
        self.history = deque()
        self.returns = MovingReturns(minimum_interval=0.09)

    def accepts_scan(self, stamp, now):
        return stamp > self.last_scan and 0 <= now-stamp <= 0.35

    def record_scan(self, rays, ray_count, stamp):
        self.last_scan = stamp
        rays = list(rays)
        if not rays or len(rays) < 0.65*ray_count:
            return
        hits = np.asarray([(x, y) for x, y, hit in rays if hit]).reshape(-1, 2)
        self.returns.update(hits, stamp)
        moving = self.returns.active(stamp)
        if moving is not None and moving.size:
            self.history.append((stamp, moving[:, 0].copy()))
        while self.history and stamp-self.history[0][0] > self.memory_seconds:
            self.history.popleft()

    def crosses_path(self, legs, now):
        bounds = self.footprint.bounds(0.50)
        history = [(stamp, centres) for stamp, centres in self.history
                   if now-stamp <= self.memory_seconds]
        if len(history) < 3:
            return False
        samples = []
        for _, points in legs:
            for a, b in zip(points, points[1:]):
                length = distance(a, b)
                count = max(1, math.ceil(length/0.35))
                delta = wrap(b.yaw-a.yaw)
                samples.extend(Point(a.x+(b.x-a.x)*fraction, a.y+(b.y-a.y)*fraction,
                                     a.yaw+delta*fraction, 0)
                               for fraction in (i/count for i in range(count)))
            samples.append(points[-1])
        stamps = []
        for stamp, centres in history:
            if any(in_box(centres, point, bounds).any() for point in samples):
                stamps.append(stamp)
        return len(stamps) >= 3 and stamps[-1]-stamps[0] >= 0.35

def can_stop(points, footprint, speed, curves, brake, latency, margin, dynamic_margin=0.0, moving=None):
    """Check actual and requested braking arcs in the latest rear-axle frame."""
    if abs(speed) < 1e-4:
        return True
    speed_magnitude = abs(speed)
    reaction_distance = speed_magnitude*latency
    stop = reaction_distance+speed*speed/(2*brake)
    start = Point(0.0, 0.0, 0.0, 0.0)
    intervals = max(1, math.ceil(stop/0.09))
    # A stationary obstacle in the initial margin can be receding during
    # a retreat. Never ignore an obstacle intersecting the physical envelope.
    initial_bounds = footprint.bounds(margin+0.05)
    physically_clear = ~in_box(points, start, footprint.bounds(0.01))
    receding = speed*points[:, 0] < -0.2*speed_magnitude
    relax = physically_clear & receding & in_box(points, start, initial_bounds)
    strict_points, receding_points = points[~relax], points[relax]
    # Check the straightening arc as well as intermediate curvature while the
    # Gazebo velocity and steering limiters transition toward stopped.
    for curve in set(curves):
        for i in range(intervals+1):
            traveled = stop*i/intervals
            pose = motion(start, math.copysign(traveled, speed), curve)
            backing = speed < 0
            back, front, width = footprint.bounds(margin+0.05)
            if backing:
                back -= dynamic_margin
            else:
                front += dynamic_margin
            if (points_in_box(strict_points, pose, (back, front, width))
                    or points_in_box(receding_points, pose, footprint.bounds(0.025))):
                return False
            if moving is not None and moving.size:
                time = (traveled/speed_magnitude if traveled <= reaction_distance else
                        latency+(speed_magnitude-math.sqrt(
                            max(0.0, speed*speed-2*brake*(traveled-reaction_distance))))/brake)
                # Beyond the short tracking horizon, expand the uncertain
                # occupancy around the last reasonably predicted position.
                forecast = moving[:, 0]+moving[:, 1]*min(time, 1.8)
                spread = 0.32+0.15*time
                if points_in_box(forecast, pose, (back-spread, front+spread, width+spread)):
                    return False
    return True

def stopping_speed(distance_m, brake, latency):
    """Maximum speed that leaves enough travel for reaction and braking."""
    delay = brake*latency
    return math.sqrt(delay*delay+2*brake*max(distance_m, 0.0))-delay

def survey_motion_limit(grid, pose, footprint, curves, velocity, brake, latency, margin):
    """Use the live pose and recent occupancy to prevent cutting a planned corner."""
    if not velocity:
        return 0.0, None
    length = min(2.5, abs(velocity)*latency+velocity*velocity/(2*brake)+0.35)
    count = max(1, math.ceil(length/0.18))
    bounds = footprint.bounds(margin+length/(2*count))
    for i in range(count+1):
        travel = length*i/count
        for curvature in curves:
            sample = motion(pose, math.copysign(travel, velocity), curvature)
            if grid.area(sample, bounds)[0]:
                return min(abs(velocity), stopping_speed(travel-length/count, brake, latency)), sample
    return abs(velocity), None

def limit_command(v, w, maximum_speed, reverse_speed, maximum_curvature):
    if not all(math.isfinite(n) for n in (v, w)):
        return 0.0, 0.0
    clipped = min(maximum_speed, max(-reverse_speed, v))
    if abs(v) < 1e-4:
        return 0.0, 0.0
    curvature = max(-maximum_curvature, min(maximum_curvature, w/v))
    return clipped, clipped*curvature
