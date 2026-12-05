from dataclasses import dataclass, field
from enum import Enum
import math


class Decision(Enum):
    PENDING = "pending"
    PENDING_UNOBSERVED = "pending_unobserved"
    ACCEPT = "accept"
    REJECT_TOO_NARROW = "reject_too_narrow"
    REJECT_OBSTRUCTED = "reject_obstructed"
    REJECT_FINAL_POSE = "reject_final_pose"
    REJECT_NO_TURNING_ROOM = "reject_no_turning_room"

    @property
    def is_reject(self):
        return self.value.startswith("reject")


@dataclass
class Bay:
    """A candidate parking bay.

    mouth: (x, y, yaw) of the bay entrance, yaw along the aisle.
    side: +1 if the bay is left of the aisle direction, -1 if right.
    goal: target rear-axle pose (x, y, yaw) when parked.
    decision: a Decision.
    detail: measurements behind the decision.
    """
    mouth: tuple
    side: int
    goal: tuple
    decision: Decision = Decision.PENDING
    detail: dict = field(default_factory=dict)
    width: float = math.nan
    depth: float = math.nan
    id: int = 0
