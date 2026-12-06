"""ROS-free parking-bay discovery, confirmation and requalification."""

from dataclasses import dataclass
import math

from ..common.geometry import Point, aligned_aisle, distance, transform, wrap
from .assessment import adaptive_parking_clearance, observed_back_wall_heading, observed_parking_pose, slot_score
from .candidates import candidate_poses, observed_row_bays


@dataclass(frozen=True)
class BayInspection:
    observed: tuple[Point, ...] = ()
    target: Point | None = None


@dataclass(frozen=True)
class BayConfirmation:
    target: Point | None
    rejection: str | None = None
    clearance: tuple[float, float] | None = None


class BayAssessor:
    def __init__(self, footprint, margin, confirm_seconds):
        self.footprint = footprint
        self.margin = margin
        # Margin for the current exploration parking attempt, reused until the next confirmation.
        self.parking_margin = margin
        self.confirm_seconds = confirm_seconds
        self.bay_candidates = []
        self.bay_failures = []
        self.exploration_bay = None
        self.pending_bay = None
        self.pending_stop_stamp = None
        self.next_slot_search = -math.inf
        self.known_slots = []

    def scenario_candidates(self, grid, pose, recent, heading, axis_vote, route_started, survey_trace):
        candidates = []
        if route_started:
            candidates = candidate_poses(grid, pose, self.footprint, recent, self.margin,
                                         heading, survey_trace=survey_trace)
            # At intersections, the other observed map axis can contain a bay.
            if not candidates and abs(axis_vote) >= 1.0:
                candidates = candidate_poses(grid, pose, self.footprint, recent, self.margin,
                                             wrap(heading+math.pi/2), survey_trace=survey_trace)
        for candidate in candidates:
            if all(distance(candidate, old) > 0.55 or abs(wrap(candidate.yaw-old.yaw)) > 0.25
                   for old in self.known_slots):
                self.known_slots.append(candidate)
        self.known_slots = self.known_slots[-60:]
        if candidates:
            return candidates
        previous = sorted((old for old in self.known_slots if distance(old, pose) < 14.0
                           and all(distance(old, bad) > 0.7 for bad in recent)),
                          key=lambda old: distance(pose, old))
        return [old for old in previous if self.qualifies(grid, old, False, survey_trace)]

    def inspect_exploration(self, grid, pose, now, route_started, axis_vote,
                            using_particle_pose, survey_trace):
        if not route_started or now < self.next_slot_search or grid is None:
            return BayInspection()
        self.next_slot_search = now+1.15
        heading = aligned_aisle(pose.yaw, axis_vote)
        if abs(wrap(heading-pose.yaw)) > 0.35:
            return BayInspection()
        observed = []
        for bay in observed_row_bays(grid, pose, self.footprint, heading):
            if all(distance(bay, previous) >= 1.7 for previous in self.bay_candidates):
                self.bay_candidates.append(bay)
                observed.append(bay)
        if using_particle_pose:
            for bay in sorted(self.bay_candidates, key=lambda point: distance(point, pose)):
                if distance(bay, pose) > 9.0 or any(distance(bay, bad) < 1.7 for bad in self.bay_failures):
                    continue
                target = observed_parking_pose(grid, bay, self.footprint, self.margin, survey_trace)
                if target is not None:
                    self.exploration_bay = bay
                    return BayInspection(tuple(observed), target)
        return BayInspection(tuple(observed))

    def reject(self, bay):
        self.bay_failures.append(bay)

    def begin_confirmation(self, target):
        self.pending_bay = target
        self.pending_stop_stamp = None

    def ready_to_confirm(self, speed, now, scan_stamps, using_particle_pose):
        if abs(speed) > 0.035:
            return False
        if self.pending_stop_stamp is None:
            self.pending_stop_stamp = now
            return False
        stopped = now-self.pending_stop_stamp
        return (stopped >= self.confirm_seconds
                and all(stamp > self.pending_stop_stamp for stamp in scan_stamps.values())
                and (using_particle_pose or stopped >= 7.0))

    def confirm(self, grid, using_particle_pose, survey_trace, path_crosses_motion, now,
                pose_quality=(0.0, 0.0), max_extra=0.0):
        bay = self.exploration_bay
        margin, clearance = self.margin, None
        if grid is not None and using_particle_pose:
            clearance = adaptive_parking_clearance(grid, bay, self.footprint, self.margin, max_extra, *pose_quality)
            margin = clearance[0]
        target = observed_parking_pose(grid, bay, self.footprint, margin, survey_trace)
        self.pending_bay = None
        if target is None:
            return BayConfirmation(None, "final_footprint_unverified", clearance)
        if not using_particle_pose:
            return BayConfirmation(None, "parking_localization_unavailable")
        self.parking_margin = margin
        # Recurring motion can occupy the mouth even between individual crossings.
        mouth = transform(Point(self.footprint.front+0.8, 0, 0, 0), (target.x, target.y, target.yaw))
        if path_crosses_motion([(-1, [mouth, target])], now):
            return BayConfirmation(target, "moving_obstacle_in_mouth", clearance)
        return BayConfirmation(target, clearance=clearance)

    def wall_aligned_target(self, target, grid, low_wall_scans, survey_trace):
        heading = observed_back_wall_heading(target, self.footprint, low_wall_scans)
        if heading is None or abs(wrap(heading-target.yaw)) < math.radians(0.3):
            return None
        corrected = Point(target.x, target.y, heading, 0)
        confirmed = observed_parking_pose(grid, corrected, self.footprint, self.parking_margin, survey_trace)
        return corrected if confirmed is not None and distance(confirmed, corrected) < 1e-6 else None

    def qualifies(self, grid, target, exploration, survey_trace):
        if exploration:
            return observed_parking_pose(
                grid, self.exploration_bay, self.footprint, self.parking_margin, survey_trace) is not None
        return slot_score(grid, target, self.footprint, self.margin, survey_trace) is not None

    def target_still_clear(self, grid, target):
        """End-of-park check for a bay that was already accepted from the aisle.

        Re-running slot_score from inside the bay judges the neighbours on a map
        smeared by odometry drift during the reverse entry, which creates ghost
        flanks and rejects good parks. Only the parked footprint can have changed.
        """
        occupied, free = grid.area(target, self.footprint.bounds(self.margin, parked=True))
        return not occupied and free >= 0.94
