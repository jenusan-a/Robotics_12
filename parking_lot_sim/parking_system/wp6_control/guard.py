"""ROS-free motion guard policy: command limiting, ramp-rate, and stopping-envelope checks."""

from dataclasses import dataclass
import math

import numpy as np

from ..common.geometry import inverse
from ..common.vehicle import Footprint
from .safety import MovingReturns, can_stop, limit_command


@dataclass(frozen=True)
class GuardDecision:
    """Result of one guard evaluation step."""

    v: float
    w: float
    status: str
    changed: bool
    warn: bool


class GuardPolicy:
    """Independent final motion authorization, free of ROS transport."""

    def __init__(self, settings, footprint, curvature):
        self.settings = settings
        self.forward_limit = max(settings[key] for key in ("survey_speed_m_s", "exploration_cruise_m_s"))
        self.footprint = footprint
        self.curvature = curvature
        self.previous_time = -math.inf
        self.issued = 0.0
        self.issued_curve = 0.0
        self.scans = {}
        self.moving_returns = MovingReturns()
        self.contact = False
        self.status = None

    @classmethod
    def from_configs(cls, settings, robot):
        footprint = Footprint.from_robot(robot)
        curvature = 0.98*math.sin(robot["steering_limit_rad"])/robot["wheelbase_m"]
        return cls(settings, footprint, curvature)

    def _report(self, reason):
        changed = reason != self.status
        if changed:
            self.status = reason
        warn = changed and reason in ("braking_clearance", "chassis_contact")
        return changed, warn

    def stop(self, reason):
        self.issued = 0.0
        changed, warn = self._report(reason)
        return GuardDecision(0.0, 0.0, reason, changed, warn)

    def record_contact(self):
        self.contact = True
        return self.stop("chassis_contact")

    def record_scan(self, topic, stamp, hits, *, track_moving=False):
        self.scans[topic] = (stamp, hits)
        if track_moving:
            self.moving_returns.update(hits, stamp)

    def body_readings(self, now, odom_pose, required_topics):
        if not all(topic in self.scans and 0 <= now-self.scans[topic][0] <= 0.42
                   for topic in required_topics):
            return None
        x, y, angle = inverse((odom_pose.x, odom_pose.y, odom_pose.yaw))
        c, s = math.cos(angle), math.sin(angle)
        points = np.concatenate([self.scans[topic][1] for topic in required_topics])
        rotation = np.array(((c, s), (-s, c)))
        offset = np.array((x, y))
        moving = self.moving_returns.active(now)
        if moving is not None:
            moving[:, 0] = moving[:, 0] @ rotation + offset
            moving[:, 1] = moving[:, 1] @ rotation
        return points @ rotation+offset, moving

    def step(self, now, raw_cmd, raw_time, odom_pose, actual_speed, actual_yaw_rate, odom_stamp, *,
             drain_scans=None, required_topics=()):
        dt = max(0, min(0.1, now-self.previous_time))
        self.previous_time = now
        if self.contact:
            return self.stop("chassis_contact")
        if (raw_cmd is None or odom_pose is None or not 0 <= now-raw_time < 0.32
                or not 0 <= now-odom_stamp < 0.32):
            return self.stop("waiting_for_command_or_odometry")
        if drain_scans is not None:
            drain_scans(now)
        readings = self.body_readings(now, odom_pose, required_topics)
        if readings is None:
            return self.stop("waiting_for_current_scan_transforms")
        points, moving = readings
        raw_v, raw_w = raw_cmd
        v, w = limit_command(raw_v, raw_w, self.forward_limit,
                             self.settings["survey_return_speed_m_s"], self.curvature)
        if not v:
            return self.stop("commanded_stop")
        if not math.isfinite(actual_speed) or not math.isfinite(actual_yaw_rate):
            return self.stop("invalid_odometry")
        if actual_speed*v < 0 and abs(actual_speed) > 0.035:
            return self.stop("stopping_before_reverse")
        requested_curve = w/v
        measured_curve = actual_yaw_rate/actual_speed if abs(actual_speed) > 0.08 else self.issued_curve
        measured_curve = max(-self.curvature, min(self.curvature, measured_curve))
        curves = (requested_curve, measured_curve, self.issued_curve, 0.0)
        # Test prospective motion even from standstill, without forcing a
        # vehicle travelling slowly to reserve the full distance at cruise speed.
        candidate = math.copysign(min(abs(v), abs(self.issued)+0.42*dt), v)
        speed_to_test = math.copysign(max(abs(candidate), abs(actual_speed)), v)
        if not can_stop(points, self.footprint, speed_to_test, curves,
                        self.settings["braking_m_s2"], self.settings["reaction_time_s"],
                        self.settings["runtime_clearance_m"], self.settings["pedestrian_expansion_m"], moving):
            # Keep a lower certified speed when the next acceleration step
            # would use all the visible braking room.
            fallback = math.copysign(min(abs(candidate), abs(actual_speed)), v)
            if (abs(fallback) < 0.035 or abs(fallback) >= abs(candidate)
                    or not can_stop(points, self.footprint, actual_speed, curves, self.settings["braking_m_s2"],
                                    self.settings["reaction_time_s"], self.settings["runtime_clearance_m"],
                                    self.settings["pedestrian_expansion_m"], moving)):
                return self.stop("braking_clearance")
            candidate = fallback
        self.issued, self.issued_curve = candidate, requested_curve
        changed, warn = self._report("motion_clear")
        return GuardDecision(candidate, candidate*requested_curve, "motion_clear", changed, warn)
