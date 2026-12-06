"""ROS-free coordination for parking, survey and recovery manoeuvres."""

from dataclasses import dataclass
import math

from ..common.geometry import Point, distance, transform, wrap
from ..common.survey import active_survey_blockages
from ..common.vehicle import Footprint
from .recovery import observation_maneuver, retreat_path
from .reverse_parking import reverse_connections, reverse_entries
from .swept_path import audit_path, audit_path_detail, split_path


@dataclass
class PathCheck:
    points: list
    legs: list | None = None
    reason: str | None = None
    conflict: Point | None = None


class ManoeuvrePlanner:
    """Keep planning history and validate candidate paths against current evidence."""

    def __init__(self, footprint, settings):
        self.footprint = footprint
        self.settings = settings
        self.parking_entry = self.parking_alternative = None
        self.failed_parking = []
        self.survey_blockages = []
        self.survey_failures = 0
        self.visited, self.rejected = [], []
        self.recovery_endpoints = []
        self.traveled = []
        self.retreat_requested = False
        self.recover_until = -math.inf

    @property
    def staging(self):
        return self.parking_entry[0] if self.parking_entry else None

    def recent_parking_failures(self, now):
        return [goal for goal, stamp in self.failed_parking if now-stamp < 35.0]

    def record_parking_failure(self, target, now):
        self.failed_parking.append((target, now))

    def record_travel(self, pose):
        self.traveled.append(pose)
        self.traveled = self.traveled[-75:]

    def record_waypoint(self, pose):
        self.survey_failures = 0
        self.visited.append(pose)

    def take_retreat_request(self):
        requested = self.retreat_requested
        self.retreat_requested = False
        return requested

    def record_survey_plan_failure(self, target, now, *, exploration, reason, start=None, conflict=None,
                                   transient=False):
        self.survey_failures += 1
        if exploration:
            self.survey_blockages = active_survey_blockages(self.survey_blockages, now)
            if not transient:
                self.survey_blockages.append((target, conflict, now))
            blocked_at_start = (start is not None and conflict and reason == "occupied_sweep"
                                and distance(start, conflict) < 0.5 and now >= self.recover_until)
            self.retreat_requested |= bool(blocked_at_start or self.survey_failures >= 7)
        else:
            self.rejected.append((target, now))
            if self.survey_failures >= 7 and now >= self.recover_until:
                self.retreat_requested = True

    def record_interruption(self, kind, target, pose, now, *, exploration, transient=False):
        if exploration:
            if kind == "survey" and not transient:
                self.survey_blockages = active_survey_blockages(self.survey_blockages, now)
                self.survey_blockages.append((target, None, now))
        elif kind == "parking":
            self.record_parking_failure(target, now)
        else:
            self.rejected.append((target, now))
            self.visited.append(pose)
        if kind != "recovery" and now >= self.recover_until:
            self.retreat_requested = True

    def choose_parking_entry(self, grid, pose, target, *, crosses_motion, margin=None):
        radius = self.settings["planning_radius_m"]
        margin = self.settings["parking_clearance_m"] if margin is None else margin
        entries = [path for path in reverse_entries(grid, target, self.footprint, radius, margin)
                   if not crosses_motion([(-1, path)])]

        def approach_cost(path):
            start = path[0]
            return distance(pose, start)+radius*abs(wrap(start.yaw-pose.yaw))

        self.parking_entry = min(entries, key=approach_cost, default=None)
        self.parking_alternative = None
        if self.parking_entry:
            distinct = [entry for entry in entries if distance(entry[0], self.staging) >= 2.0]
            self.parking_alternative = min(distinct, key=approach_cost, default=None)

    def reconsider_parking_entry(self, reason, using_particle_pose):
        if (not self.parking_alternative or not using_particle_pose
                or reason in ("moving_obstacle_in_sweep", "parking_localization_unavailable")):
            return None
        self.parking_entry, self.parking_alternative = self.parking_alternative, None
        return self.staging

    def staged_parking_fallback(self, target, grid, reason, staged):
        if staged or reason not in ("no_final_reverse_approach", "occupied_sweep", "planner_result_208"):
            return None
        staging = transform(Point(1.30, 0, 0, 0), (target.x, target.y, target.yaw))
        margin = self.settings["parking_clearance_m"]
        if not audit_path(grid, [(-1, [staging, target])], self.footprint, margin, strict=True):
            return staging
        return None

    def check_path(self, points, start, plan_goal, target, *, kind, staged, exploration,
                   using_particle_pose, route_started, snapshot, crosses_motion, parking_margin=None):
        if len(points) < 2 or distance(start, points[0]) > 0.48:
            return PathCheck(points, reason="empty_or_disconnected_path")
        tolerance = 0.17 if staged else 0.27 if exploration else 0.22
        heading_tolerance = 0.22 if exploration and kind == "survey" else 0.13
        if (distance(plan_goal, points[-1]) > tolerance
                or abs(wrap(plan_goal.yaw-points[-1].yaw)) > heading_tolerance):
            return PathCheck(points, reason="path_stops_short_or_at_wrong_heading")
        if staged and exploration and self.parking_entry:
            legs = split_path(points)+[(-1, [points[-1], *self.parking_entry[1:]])]
            points = [*points, *self.parking_entry[1:]]
        else:
            if staged:
                points = [*points, *self.staged_insertion(points[-1], target)]
            legs = split_path(points)
        if not legs:
            return PathCheck(points, reason="empty_or_disconnected_path")
        tight = kind == "parking"
        if tight and exploration and not using_particle_pose:
            return PathCheck(points, reason="parking_localization_unavailable")
        if tight and (legs[-1][0] != -1 or distance(legs[-1][1][0], points[-1]) < 0.45):
            return PathCheck(points, reason="no_final_reverse_approach")
        if not tight and not route_started and legs[0][0] != 1:
            return PathCheck(points, reason="initial_motion_must_be_forward")
        grid = snapshot()
        survey = exploration and kind == "survey"
        margin = self.settings["exploration_survey_margin_m" if survey else "parking_clearance_m"]
        if tight and parking_margin is not None:
            margin = parking_margin
        reason, conflict = audit_path_detail(grid, legs, self.footprint, margin, strict=tight or exploration)
        if survey and not reason:
            conflict = next((point for point in points[::2] if distance(start, point) > 0.8
                             and not grid.has_ground_observation(point)), None)
            if conflict:
                reason = "unobserved_ground"
        if exploration and not reason and crosses_motion(legs):
            reason = "moving_obstacle_in_sweep"
        return PathCheck(points, legs, reason, conflict)

    @staticmethod
    def staged_insertion(start, target):
        delta = wrap(target.yaw-start.yaw)
        steps = math.ceil(distance(start, target)/0.12)
        return [Point(start.x+(target.x-start.x)*i/steps, start.y+(target.y-start.y)*i/steps,
                      start.yaw+delta*i/steps, 0) for i in range(1, steps+1)]

    def parking_reverse(self, grid, pose, target, *, crosses_motion, margin=None):
        if grid is None:
            return None
        margin = self.settings["parking_clearance_m"] if margin is None else margin
        for points in reverse_connections(pose, target, self.settings["planning_radius_m"]):
            legs = [(-1, points)]
            if not audit_path(grid, legs, self.footprint, margin, strict=True) and not crosses_motion(legs):
                return legs
        return None

    def recover_exploration(self, grid, pose, now, *, crosses_motion):
        margin = self.settings["parking_clearance_m"]
        radius = self.settings["planning_radius_m"]
        exit_margin = self.settings["exploration_survey_margin_m"]+0.08
        if grid.area(pose, self.footprint.bounds(margin))[0]:
            if grid.area(pose, self.footprint.bounds(0.02))[0]:
                return None
            # Check the endpoint at full clearance even when starting in a tight pose.
            margin = 0.02
        legs = observation_maneuver(grid, pose, self.footprint, radius, self.recovery_endpoints,
                                    directions=(1,), margin=margin, exit_margin=exit_margin, exclude_recent=True)
        if not legs or crosses_motion(legs):
            legs = next((path for length in (1.5, 2.6, 3.5)
                         if (path := retreat_path(self.traveled, pose, radius=length))
                         and grid.area(path[0][1][-1], self.footprint.bounds(exit_margin)) == (False, 1.0)
                         and all(distance(path[0][1][-1], old) >= 0.8 for old in self.recovery_endpoints)
                         and not audit_path(grid, path, self.footprint, margin, strict=True)
                         and not crosses_motion(path)), None)
        if not legs:
            reverse = observation_maneuver(grid, pose, self.footprint, radius, self.recovery_endpoints,
                                           directions=(-1,), margin=margin, exit_margin=exit_margin,
                                           exclude_recent=True)
            if reverse and not crosses_motion(reverse):
                legs = reverse
        if not legs:
            return None
        target = legs[0][1][-1]
        self.record_waypoint(target)
        self.recover_until = now+18.0
        self.recovery_endpoints.append(target)
        self.recovery_endpoints = self.recovery_endpoints[-8:]
        return legs

    def start_retreat(self, grid, pose, now, *, exploration, route_started):
        legs = retreat_path(self.traveled, pose, radius=8.0 if exploration else 3.5)
        # The path has already been driven. Audit the body here and leave the
        # larger steering envelope to the live motion guard.
        body = Footprint(self.footprint.back, self.footprint.front,
                         self.footprint.parked_half_width, self.footprint.parked_half_width)
        from_history = bool(legs and not audit_path(grid, legs, body, 0.02))
        if not from_history and route_started and self.survey_failures >= 7:
            legs = observation_maneuver(grid, pose, self.footprint,
                                        self.settings["planning_radius_m"], self.visited)
        elif not from_history:
            return None, False
        if legs:
            self.recover_until = now+30.0
            self.survey_failures = 0
            self.traveled = []
        return legs, from_history
