"""Parking decisions and stop-before-planning transitions, independent of ROS."""

from dataclasses import dataclass
from enum import Enum
import math

from ..common.geometry import wrap
from ..wp2_space_assessment import Decision


class State(Enum):
    SEARCHING = "searching"
    STOPPING = "stopping"
    OBSERVING = "observing"
    RETRYING = "retrying"
    PLANNING = "planning"
    EXECUTING = "executing"
    BLOCKED = "blocked"
    VERIFYING = "verifying"
    PARKED = "parked"
    FAILED = "failed"


class Action(Enum):
    HOLD = "hold"
    SEARCH = "search"
    REQUEST_PLAN = "request_plan"
    EXECUTE = "execute"
    FINISHED = "finished"


@dataclass(frozen=True)
class Config:
    stop_speed: float = 0.035
    observation_s: float = 2.2
    assessment_timeout_s: float = 8.0
    plan_timeout_s: float = 8.0
    blocked_timeout_s: float = 7.0
    execution_timeout_s: float = 120.0
    verification_timeout_s: float = 8.0
    retry_s: float = 15.0
    reassessment_retry_s: float = 3.0
    reassessment_retries: int = 2
    max_age_s: float = 0.4
    verify_s: float = 1.5
    position_tolerance_m: float = 0.32
    heading_tolerance_rad: float = math.radians(10)

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError("State-machine limits must be finite and positive")
        if (self.assessment_timeout_s <= max(self.observation_s, self.reassessment_retry_s)
                or self.verification_timeout_s <= self.verify_s):
            raise ValueError("Timeouts must exceed the required observation/verification duration")
        if type(self.reassessment_retries) is not int:
            raise ValueError("Reassessment retry count must be an integer")


@dataclass(frozen=True)
class PlanResult:
    request_id: int
    bay_id: int
    safe: bool
    plan: object = None
    map_stamp: float = -math.inf
    reason: str = ""


@dataclass(frozen=True)
class ExecutionFeedback:
    request_id: int
    status: str


@dataclass(frozen=True)
class Observation:
    now: float
    pose: tuple
    speed: float
    pose_stamp: float
    map_stamp: float
    safety_stamp: float
    safety_clear: bool
    bays: tuple = ()
    assessment_stamp: float = None
    plan_result: PlanResult = None
    execution: ExecutionFeedback = None
    emergency_stop: bool = False


@dataclass(frozen=True)
class Command:
    action: Action
    reason: str
    bay_id: int = None
    request_id: int = None
    target: tuple = None
    plan: object = None
    cancel_request_id: int = None


class ParkingStateMachine:
    def __init__(self, config=None):
        self.config = config or Config()
        self.state = State.SEARCHING
        self.bay = self.plan = None
        self.request_id = 0
        self.request_map_stamp = None
        self.since = self.stopped_since = self.blocked_since = None
        self.last_time = None
        self.cooldowns = {}
        self.accepted_ids = set()
        self.rejected_ids = set()
        self.reassessment_attempts = {}
        self.retry_until = None
        self.events = []

    def _change(self, state, now, reason):
        if state != self.state:
            self.events.append(dict(time_s=now, previous=self.state.value,
                                    state=state.value, reason=reason,
                                    bay_id=self.bay.id if self.bay else None))
            self.state, self.since = state, now

    @staticmethod
    def _valid_bay(bay):
        return (bay.id > 0 and bay.goal is not None and len(bay.goal) == 3
                and len(bay.mouth) == 3 and all(math.isfinite(x) for x in (*bay.goal, *bay.mouth)))

    @staticmethod
    def _finite(values):
        try:
            return all(not isinstance(v, bool) and math.isfinite(v) for v in values)
        except (TypeError, ValueError):
            return False

    def observation_error(self, obs):
        try:
            valid = len(obs.pose) == 3 and self._finite(
                (obs.now, obs.speed, *obs.pose, obs.pose_stamp, obs.map_stamp, obs.safety_stamp))
        except TypeError:
            valid = False
        if not valid or type(obs.safety_clear) is not bool or type(obs.emergency_stop) is not bool:
            return "invalid_observation"
        if obs.emergency_stop or (self.last_time is not None and obs.now < self.last_time):
            return "emergency_or_clock_reset"
        if any(not 0 <= obs.now-stamp <= self.config.max_age_s
               for stamp in (obs.pose_stamp, obs.map_stamp, obs.safety_stamp)):
            return "stale_observation"
        return None

    def _command(self, action, reason, cancel=None):
        return Command(action, reason, self.bay.id if self.bay else None,
                       self.request_id if self.request_map_stamp is not None else None,
                       self.bay.goal if self.bay else None,
                       self.plan if action == Action.EXECUTE else None, cancel)

    def _drop_plan(self):
        cancel = self.request_id if self.request_map_stamp is not None else None
        self.plan = self.request_map_stamp = None
        self.stopped_since = None
        return cancel

    def _defer(self, now, reason):
        if self.bay:
            self.cooldowns[self.bay.id] = now + self.config.retry_s
        cancel = self._drop_plan()
        self._change(State.SEARCHING, now, reason)
        self.bay = None
        self.retry_until = None
        return self._command(Action.HOLD, reason, cancel)

    def _retry_reassessment(self, now):
        bay_id = self.bay.id
        attempts = self.reassessment_attempts.get(bay_id, 0)
        if attempts >= self.config.reassessment_retries:
            self.rejected_ids.add(bay_id)
            return self._defer(now, "reassessment_retries_exhausted")
        self.reassessment_attempts[bay_id] = attempts+1
        self.retry_until = now+self.config.reassessment_retry_s
        self.stopped_since = now
        self._change(State.RETRYING, now, "previously_accepted_bay_obstructed")
        self.events.append(dict(time_s=now, state="reassessment_retry", bay_id=bay_id,
                                attempt=attempts+1, retry_at_s=self.retry_until))
        return self._command(Action.HOLD, "waiting_to_reassess")

    def step(self, obs):
        cfg, now = self.config, obs.now
        if self.state in (State.PARKED, State.FAILED):
            action = Action.FINISHED if self.state == State.PARKED else Action.HOLD
            return self._command(action, self.state.value)
        error = self.observation_error(obs)
        if error is None or error == "stale_observation":
            self.last_time = now
        if error:
            cancel = self._drop_plan()
            state = (State.STOPPING if self.bay else State.SEARCHING) if error == "stale_observation" else State.FAILED
            self._change(state, now if self._finite((now,)) else None, error)
            return self._command(Action.HOLD, error, cancel)
        if not obs.safety_clear:
            self.blocked_since = now if self.blocked_since is None else self.blocked_since
            cancel = self._drop_plan()
            self._change(State.BLOCKED, now, "obstacle_stop")
            if self.bay and now-self.blocked_since >= cfg.blocked_timeout_s:
                self.cooldowns[self.bay.id] = now+cfg.retry_s
                self.events.append(dict(time_s=now, state="bay_deferred", bay_id=self.bay.id,
                                        reason="obstacle_timeout"))
                self.bay = None
            return self._command(Action.HOLD, "obstacle_stop", cancel)
        self.blocked_since = None
        if self.state == State.BLOCKED:
            self._change(State.STOPPING if self.bay else State.SEARCHING, now, "obstacle_cleared")

        self.accepted_ids.update(b.id for b in obs.bays if b.decision == Decision.ACCEPT)
        if self.state == State.SEARCHING:
            candidates = [b for b in obs.bays if self._valid_bay(b)
                          and b.decision in (Decision.ACCEPT, Decision.PENDING_UNOBSERVED)
                          and b.id not in self.rejected_ids
                          and now >= self.cooldowns.get(b.id, -math.inf)]
            if not candidates:
                return self._command(Action.SEARCH, "no_candidate")
            self.bay = min(candidates, key=lambda b: math.dist(obs.pose[:2], b.mouth[:2]))
            self._change(State.STOPPING, now, "candidate_found")
            return self._command(Action.HOLD, "stop_before_assessment")

        if self.state in (State.STOPPING, State.OBSERVING, State.RETRYING):
            if abs(obs.speed) > cfg.stop_speed:
                self.stopped_since = None
                self._change(State.STOPPING, now, "waiting_for_standstill")
                return self._command(Action.HOLD, "waiting_for_standstill")
            if self.stopped_since is None:
                self.stopped_since = now
                self._change(State.OBSERVING, now, "observing_from_standstill")
            if self.retry_until is not None and now < self.retry_until:
                return self._command(Action.HOLD, "waiting_to_reassess")
            if now-self.stopped_since >= cfg.assessment_timeout_s:
                return self._defer(now, "assessment_timeout")
            assessed = obs.assessment_stamp
            earliest = max(self.stopped_since, self.retry_until or self.stopped_since)
            if (now-self.stopped_since < cfg.observation_s or assessed is None
                    or not self._finite((assessed,)) or not earliest < assessed <= obs.map_stamp
                    or now-assessed > cfg.max_age_s):
                return self._command(Action.HOLD, "waiting_for_fresh_assessment")
            fresh = next((b for b in obs.bays if b.id == self.bay.id), None)
            if fresh is None or not self._valid_bay(fresh) or fresh.decision != Decision.ACCEPT:
                if fresh and fresh.decision.is_reject and self.bay.id in self.accepted_ids:
                    return self._retry_reassessment(now)
                return self._defer(now, "bay_not_accepted_after_stop")
            self.bay = fresh
            self.accepted_ids.add(fresh.id)
            self.reassessment_attempts.pop(fresh.id, None)
            self.retry_until = None
            self.request_id += 1
            self.request_map_stamp = obs.map_stamp
            self._change(State.PLANNING, now, "request_checked_reverse_path")
            return self._command(Action.REQUEST_PLAN, "request_checked_reverse_path")

        if self.state == State.PLANNING:
            if abs(obs.speed) > cfg.stop_speed:
                cancel = self._drop_plan()
                self._change(State.STOPPING, now, "movement_during_planning")
                return self._command(Action.HOLD, "movement_during_planning", cancel)
            if now-self.since >= cfg.plan_timeout_s:
                return self._defer(now, "planning_timeout")
            result = obs.plan_result
            if result is None or (result.request_id, result.bay_id) != (self.request_id, self.bay.id):
                return self._command(Action.HOLD, "waiting_for_matching_plan")
            if (result.safe is not True or result.plan is None or not self._finite((result.map_stamp,))
                    or not self.request_map_stamp <= result.map_stamp <= now
                    or now-result.map_stamp > cfg.max_age_s):
                return self._defer(now, result.reason or "path_unverified")
            self.plan = result.plan
            self._change(State.EXECUTING, now, "checked_path_ready")
            return self._command(Action.EXECUTE, "checked_path_ready")

        if self.state == State.EXECUTING:
            if now-self.since >= cfg.execution_timeout_s:
                return self._defer(now, "execution_timeout")
            feedback = obs.execution
            if feedback and feedback.request_id == self.request_id:
                if feedback.status == "failed":
                    return self._defer(now, "execution_failed")
                if feedback.status == "complete":
                    self.stopped_since = None
                    self._change(State.VERIFYING, now, "verify_final_pose")
                    return self._command(Action.HOLD, "verify_final_pose", self.request_id)
            return self._command(Action.EXECUTE, "following_checked_path")

        if self.state == State.VERIFYING:
            if now-self.since >= cfg.verification_timeout_s:
                return self._defer(now, "verification_timeout")
            error = math.dist(obs.pose[:2], self.bay.goal[:2])
            heading_error = abs(wrap(obs.pose[2]-self.bay.goal[2]))
            if error > cfg.position_tolerance_m or heading_error > cfg.heading_tolerance_rad:
                return self._defer(now, "final_pose_outside_tolerance")
            if abs(obs.speed) > cfg.stop_speed:
                self.stopped_since = None
            else:
                self.stopped_since = now if self.stopped_since is None else self.stopped_since
                if now-self.stopped_since >= cfg.verify_s:
                    self._change(State.PARKED, now, "verified_standstill")
                    return self._command(Action.FINISHED, "verified_standstill")
            return self._command(Action.HOLD, "verifying_standstill")
        raise RuntimeError(f"Unhandled state: {self.state}")
