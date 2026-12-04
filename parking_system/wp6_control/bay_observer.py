"""WP2 cache integration and fresh assessment for the selected bay."""

from copy import deepcopy
from dataclasses import dataclass, replace
import math

from ..wp2_space_assessment import assess, find_bays


@dataclass(frozen=True)
class BayUpdate:
    bays: tuple
    map_stamp: float
    assessed_id: int = None
    assessment_stamp: float = None


class BayObserver:
    def __init__(self, vehicle, assessment_config):
        self.vehicle = vehicle
        self.config = deepcopy(assessment_config)
        self.known = ()
        self.last_stamp = -math.inf

    def update(self, grid, pose, aisle_yaw, map_stamp, selected_id=None):
        if not math.isfinite(map_stamp):
            raise ValueError("Map timestamp must be finite")
        if map_stamp <= self.last_stamp:
            return BayUpdate(deepcopy(self.known), self.last_stamp)
        found = find_bays(grid, pose, aisle_yaw, self.vehicle, self.config,
                          known=deepcopy(self.known))
        reported = deepcopy(found)
        selected = next((b for b in reported if b.id == selected_id), None)
        assessed_id = assessment_stamp = None
        if selected is not None:
            assess(grid, selected, self.vehicle, self.config)
            assessed_id, assessment_stamp = selected.id, map_stamp
        self.known, self.last_stamp = tuple(found), map_stamp
        return BayUpdate(tuple(reported), map_stamp, assessed_id, assessment_stamp)


def step_with_map(machine, observer, observation, grid, aisle_yaw):
    """Run the decision core with WP2 observations in the same coordinate frame as the pose."""
    numbers = (observation.now, observation.speed, *observation.pose,
               observation.pose_stamp, observation.map_stamp, observation.safety_stamp)
    if (machine.state.value in ("parked", "failed") or observation.emergency_stop
            or len(observation.pose) != 3 or not all(math.isfinite(v) for v in numbers)
            or (machine.last_time is not None and observation.now < machine.last_time)
            or any(not 0 <= observation.now-stamp <= machine.config.max_age_s
                   for stamp in (observation.pose_stamp, observation.map_stamp, observation.safety_stamp))
            or not observation.safety_clear):
        return machine.step(observation)
    selected_id = machine.bay.id if machine.bay else None
    update = observer.update(grid, observation.pose, aisle_yaw, observation.map_stamp, selected_id)
    return machine.step(replace(observation, bays=update.bays,
                                assessment_stamp=update.assessment_stamp,
                                map_stamp=update.map_stamp))
