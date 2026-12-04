import math

import numpy as np

from ..common.geometry import to_world
from .bay import Decision
from .clearance import clearances
from .detect import detect
from .footprint import final_pose_check, needed_width


def front_room(grid, bay, vehicle, reach, step=0.05):
    """Known-free distance from the bay mouth straight out across the aisle, over the robot's width.

    Stops at the first cell that is not known free. Returns (distance, seen): seen is False when an
    unobserved cell ended it rather than an obstacle. Nothing within reach gives (reach, True).
    """
    offsets = np.linspace(-vehicle.steered_half_width, vehicle.steered_half_width, 9)
    starts = to_world(bay.mouth, np.column_stack((offsets, np.zeros_like(offsets))))
    s = np.arange(0.0, reach, step)
    direction = np.array([np.cos(bay.goal[2]), np.sin(bay.goal[2])])
    room, seen = reach, True
    for start in starts:
        occupied, free = grid.classify(start + s[:, None]*direction)
        blocked = np.flatnonzero(~free)
        if len(blocked) and s[blocked[0]] < room:
            room, seen = float(s[blocked[0]]), bool(occupied[blocked[0]])
    return room, seen


def assess(grid, bay, vehicle, cfg):
    """Decide whether a detected bay is usable, from the map alone.

    Sets bay.decision to ACCEPT, a REJECT_ reason, or PENDING_UNOBSERVED when too little of the
    footprint has been seen; bay.detail holds the measurements. Whether a reverse path
    into the bay exists is decided afterwards by manoeuvre planning.
    """
    if bay.goal is None:
        return bay.decision
    _, occupied, free = final_pose_check(grid, bay, vehicle, cfg)
    room, seen = front_room(grid, bay, vehicle, cfg["clearance_range_m"] + cfg["min_front_room_m"])
    bay.detail.update(occupied_points=occupied, free_fraction=round(free, 3), width_m=round(bay.width, 2),
                      needed_width_m=round(needed_width(vehicle, cfg), 2), front_room_m=round(room, 2), front_room_seen=seen,
                      **clearances(grid, bay.goal, vehicle, cfg))
    if bay.width < needed_width(vehicle, cfg):
        bay.decision = Decision.REJECT_TOO_NARROW
    elif occupied:
        bay.decision = Decision.REJECT_FINAL_POSE
    elif free < cfg["min_free_fraction"]:
        bay.decision = Decision.PENDING_UNOBSERVED
    elif room < cfg["min_front_room_m"]:
        bay.decision = Decision.REJECT_NO_TURNING_ROOM if seen else Decision.PENDING_UNOBSERVED
    else:
        bay.decision = Decision.ACCEPT
    return bay.decision


def find_bays(grid, pose, aisle_yaw, vehicle, cfg, known=(), match_m=0.5):
    """Detect and assess bays near the robot, keeping decisions already made.

    WP6: call this once per map update while searching, passing back the list it returned last
    time. A bay already accepted or rejected keeps its decision; pending bays are assessed again.
    Returns the updated list of bays.
    """
    bays = list(known)
    for found in detect(grid, pose, aisle_yaw, vehicle, cfg):
        old = next((b for b in bays if math.dist(b.mouth[:2], found.mouth[:2]) < match_m), None)
        if old is not None and old.decision not in (Decision.PENDING, Decision.PENDING_UNOBSERVED):
            continue
        assess(grid, found, vehicle, cfg)
        if old is None:
            found.id = len(bays) + 1
            bays.append(found)
        else:
            found.id = old.id
            bays[bays.index(old)] = found
    return bays
