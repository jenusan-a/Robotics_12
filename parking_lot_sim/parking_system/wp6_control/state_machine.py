"""ROS-free supervisory decisions for mission execution."""

from dataclasses import dataclass
from enum import Enum
import math

from ..common.geometry import Point, distance, wrap
from .safety import survey_motion_limit
from .tracking import PathFollower, survey_speed_profile


class State(str, Enum):
    INITIALIZING = "initializing"
    CHOOSING = "choosing"
    CONFIRMING_BAY = "confirming_bay"
    WAITING_FOR_CLEAR_ROUTE = "waiting_for_clear_route"
    PLANNING_PARKING = "planning_parking"
    PLANNING_SURVEY = "planning_survey"
    EXECUTING_PARKING = "executing_parking"
    EXECUTING_SURVEY = "executing_survey"
    EXECUTING_RECOVERY = "executing_recovery"
    VERIFYING_PARK = "verifying_park"
    HOLDING_PARKING = "holding_parking"
    PARKED = "parked"
    FAILED = "failed"
    INTERRUPTED = "interrupted"


class Action(Enum):
    WAIT = "wait"
    CONFIRM = "confirm"
    FOLLOW = "follow"
    CHOOSE = "choose"
    PLAN_TIMEOUT = "planner_timeout"
    VERIFY = "verify"
    RECHECK = "recheck"
    HOLD = "hold"
    RETRY = "retry"
    FAIL = "fail"
    DRIVE = "drive"
    STOPPING = "stopping"
    SETTLED = "settled"
    SHIFT = "shift"
    DEVIATED = "deviated"


TRANSIENT_STOP_REASONS = frozenset({
    "starting",
    "commanded_stop",
    "waiting_for_command_or_odometry",
    "waiting_for_current_scan_transforms",
    "stopping_before_reverse",
})


@dataclass(frozen=True)
class Command:
    action: Action
    speed: float
    yaw_rate: float


@dataclass(frozen=True)
class SurveyLimit:
    command: Command
    new_conflict: Point | None = None
    requires_replan: bool = False


@dataclass(frozen=True)
class ParkingHold:
    since: float
    reason: str
    reverse_only: bool


@dataclass(frozen=True)
class HoldDecision:
    action: Action
    reason: str
    reverse_only: bool = False


@dataclass(frozen=True)
class ParkVerification:
    position_error: float
    heading_error: float
    observed_fraction: float


class Supervisor:
    def __init__(self, footprint, settings):
        self.footprint = footprint
        self.settings = settings
        self.state = State.INITIALIZING
        self.follower = None
        self.parking_locked = False
        self.parking_hold = None
        self.parking_retry_used = False
        self.parking_reverse_profile = None
        self.parking_wall_refined = False
        self.last_safety_review = -math.inf
        self.survey_clearance_limited = False
        self.path_start = None
        self.last_motion = self.last_motion_pose = None
        self.paused_since = None
        self.stopped_since = self.park_anchor = None

    def next_action(self, now, speed, *, confirmation_pending, plan_requested_at, next_choice):
        if confirmation_pending:
            return Action.CONFIRM
        if self.follower:
            return Action.FOLLOW
        if self.state == State.VERIFYING_PARK:
            return Action.VERIFY
        if self.state == State.HOLDING_PARKING:
            return Action.RECHECK
        if plan_requested_at is not None:
            return Action.PLAN_TIMEOUT if now-plan_requested_at > 8.0 else Action.WAIT
        if now >= next_choice and abs(speed) <= 0.035:
            return Action.CHOOSE
        return Action.WAIT

    def pause_tracking(self, now):
        if self.follower and self.paused_since is None:
            self.paused_since = now

    def resume_tracking(self, now):
        if self.paused_since is not None:
            if self.last_motion is not None:
                self.last_motion += max(0.0, now-self.paused_since)
            self.paused_since = None

    def follow(self, start, legs, *, exploration, kind):
        limits = None
        if exploration and kind == "survey":
            limits = (self.settings["exploration_cruise_m_s"], self.settings["braking_m_s2"])
        self.follower = PathFollower(legs, survey_limits=limits)
        self.survey_clearance_limited = False
        self.path_start = start

    def retreat(self, start, legs, now):
        self.follower = PathFollower(legs)
        self.path_start = start
        self.record_progress(start, now)

    def stop_following(self):
        self.follower = None

    def commit_parking(self, legs):
        self.parking_locked = True
        self.parking_reverse_profile = survey_speed_profile(
            legs[-1][1], self.settings["exploration_reverse_m_s"], self.settings["braking_m_s2"],
            curve_acceleration=0.065)

    def record_progress(self, pose, now):
        self.last_motion_pose, self.last_motion = pose, now

    def made_progress(self, pose, now):
        if distance(pose, self.last_motion_pose) > 0.14:
            self.record_progress(pose, now)
            return True
        return False

    def survey_route_underway(self, pose):
        return distance(pose, self.path_start) > 0.50

    def stall_reason(self, now, guard, *, exploration, kind):
        transient = guard in TRANSIENT_STOP_REASONS
        wait = 2.8 if exploration and kind == "survey" and not transient else self.settings["obstacle_wait_s"]
        if now-self.last_motion > wait:
            return "no_progress" if guard == "motion_clear" else guard
        return None

    def path_to_review(self, pose, now):
        if now-self.last_safety_review < 0.55:
            return None
        self.last_safety_review = now
        direction, points = self.follower.legs[0]
        ahead = [point for point in points[self.follower.index:] if distance(pose, point) <= 2.8]
        return [(direction, [pose, *ahead])] if ahead else None

    def reverse_insertion(self, exploration, kind):
        return (exploration and kind == "parking" and self.follower.legs[0][0] < 0
                and len(self.follower.legs) == 1)

    def should_refine_heading(self, pose, target):
        return (not self.parking_wall_refined and 1.25 <= distance(pose, target) <= 3.6
                and abs(wrap(pose.yaw-target.yaw)) < 0.30)

    def track(self, pose, speed, *, kind, exploration, staged, reverse_insertion):
        tight = kind == "parking"
        direction = self.follower.legs[0][0]
        if kind == "recovery":
            cruise = 0.40 if exploration else 0.30
        elif exploration:
            cruise = self.settings["exploration_reverse_m_s" if direction < 0 else
                                   "exploration_approach_m_s" if tight else "exploration_cruise_m_s"]
        else:
            cruise = self.settings["reverse_speed_m_s" if direction < 0 else
                                   "approach_speed_m_s" if tight else "survey_speed_m_s"]
        action, v, w, _ = self.follower.update(
            pose, speed, cruise, self.settings["braking_m_s2"], tight,
            speed_profile=self.parking_reverse_profile if reverse_insertion else None,
            inspection_approach=exploration and kind == "survey",
            staging_approach=exploration and tight and staged and len(self.follower.legs) > 1,
            align_final=reverse_insertion)
        return Command(Action(action), v, w)

    def limit_survey_command(self, command, grid, pose, speed, yaw_rate):
        if grid is None:
            return SurveyLimit(Command(Action.STOPPING, 0.0, 0.0))
        v, w = command.speed, command.yaw_rate
        curvature_limit = 1.0/self.settings["planning_radius_m"]
        requested = max(-curvature_limit, min(curvature_limit, w/v))
        measured = yaw_rate/speed if abs(speed) > 0.15 else requested
        measured = max(-curvature_limit, min(curvature_limit, measured))
        limit, conflict = survey_motion_limit(
            grid, pose, self.footprint, (requested, measured), math.copysign(max(abs(v), abs(speed)), v),
            self.settings["braking_m_s2"], self.settings["reaction_time_s"],
            self.settings["exploration_survey_margin_m"]-0.16)
        limited = conflict is not None and limit < abs(v)
        new_conflict = conflict if limited and not self.survey_clearance_limited else None
        self.survey_clearance_limited = limited
        if not limited:
            return SurveyLimit(command)
        return SurveyLimit(
            Command(command.action, math.copysign(limit, v), w*(limit/abs(v))),
            new_conflict, limit <= 0.035 and abs(speed) <= 0.035)

    def interrupt(self, now, reason, *, exploration, kind):
        insertion = self.state == State.VERIFYING_PARK or bool(self.follower and len(self.follower.legs) == 1)
        self.stop_following()
        if exploration and kind == "parking" and self.parking_locked:
            if self.state == State.VERIFYING_PARK:
                return Action.FAIL
            self.parking_hold = ParkingHold(now, reason, insertion)
            return Action.HOLD
        return Action.CHOOSE

    def hold_ready(self, speed, now, scan_stamps, localized):
        since = self.parking_hold.since
        return (abs(speed) <= 0.035 and all(stamp > since for stamp in scan_stamps.values())
                and (localized or now-since >= self.settings["obstacle_wait_s"]))

    def decide_hold(self, pose, target, *, has_map, localized, inside_bay, bay_qualifies):
        hold = self.parking_hold
        self.parking_hold = None
        if not has_map or not localized:
            return HoldDecision(Action.FAIL, "localization_or_map_unavailable")
        inside = inside_bay()
        if inside and distance(pose, target) <= self.settings["final_position_m"]:
            self.reset_standstill()
            return HoldDecision(Action.VERIFY, hold.reason)
        if inside or hold.reason != "tracking_error" or self.parking_retry_used:
            return HoldDecision(Action.FAIL, hold.reason)
        if not bay_qualifies():
            return HoldDecision(Action.FAIL, "bay_unverified")
        self.parking_retry_used = True
        return HoldDecision(Action.RETRY, hold.reason, hold.reverse_only)

    def reset_standstill(self):
        self.stopped_since = self.park_anchor = None

    def verify_park(self, pose, target, speed, now, grid, steering, margin=None):
        position = distance(pose, target)
        heading = math.degrees(abs(wrap(pose.yaw-target.yaw)))
        centered = all(abs(angle) < 0.12 for angle in steering)
        margin = self.settings["parking_clearance_m"] if margin is None else margin
        blocked, observed = grid.area(pose, self.footprint.bounds(margin, parked=centered))
        if (blocked or observed < 0.94 or position > self.settings["final_position_m"]
                or heading > self.settings["final_yaw_deg"]):
            return Action.FAIL, None
        if abs(speed) > 0.035 or (self.park_anchor and distance(pose, self.park_anchor) > 0.035):
            self.reset_standstill()
            return Action.WAIT, None
        if self.stopped_since is None:
            self.stopped_since = now
            self.park_anchor = pose
        if now-self.stopped_since >= self.settings["standstill_s"]:
            return Action.VERIFY, ParkVerification(position, heading, observed)
        return Action.WAIT, None
