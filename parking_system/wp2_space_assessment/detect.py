import math

import numpy as np

from ..common.geometry import compose, to_world, wrap
from .assessment import needed_width
from .bay import Bay, Decision


def row_line(grid, frame, side, near=0.0, x_range=(-4.0, 16.0), reach=9.0):
    hits = []
    for x in np.arange(*x_range, 0.25):
        start = to_world(frame, [(x, 0.0)])[0]
        d = grid.ray(start, frame[2] + side*math.pi/2, reach)
        # Hits nearer than any row (e.g. the S3 aisle obstacle) would pull the row line into the aisle.
        hits.append(np.nan if d is None or d < near else d)
    hits = np.asarray(hits)
    if np.isfinite(hits).mean() < 0.3:
        return None
    return float(np.nanpercentile(hits, 15))


def detect(grid, pose, aisle_yaw, vehicle, cfg):
    frame = (pose[0], pose[1], aisle_yaw)
    needed = needed_width(vehicle, cfg)
    lo, hi, step = -cfg["search_behind_m"], cfg["search_ahead_m"], 0.05
    xs = np.arange(lo, hi, step)
    found = []
    for side in (-1, 1):
        row = row_line(grid, frame, side, cfg["row_distance_m"][0])
        if row is None or not cfg["row_distance_m"][0] <= row <= cfg["row_distance_m"][1]:
            continue
        probe = to_world(frame, np.column_stack((xs, np.full_like(xs, side*(row + cfg["probe_depth_m"])))))
        _, free = grid.classify(probe, ground_free=True)
        closed = np.zeros(len(xs), dtype=bool)
        for depth in (0.0, 0.15, 0.3, 0.45):
            line = to_world(frame, np.column_stack((xs, np.full_like(xs, side*(row + depth)))))
            closed |= grid.classify(line)[0]
        walls = xs[closed]
        for run in _runs(xs[free], step*1.5):
            width = run[-1] - run[0] + step
            if width < cfg["min_opening_m"]:
                continue
            if not (np.any((walls < run[0]) & (walls > run[0] - 0.6)) and
                    np.any((walls > run[-1]) & (walls < run[-1] + 0.6))):
                continue
            xc = (run[0] + run[-1])/2
            if width < needed:
                bay = Bay(mouth=_bay_frame(frame, side, row, xc)[:2] + (frame[2],), side=side,
                          goal=None, decision=Decision.REJECT_TOO_NARROW,
                          detail={"opening_m": round(width, 2), "needed_m": round(needed, 2)},
                          width=width)
                found.append(bay)
                continue
            mouth = _bay_frame(frame, side, row, xc)
            inside = to_world(mouth, [(0.3, 0.0)])[0]
            depth = grid.ray(inside, mouth[2], cfg["max_bay_depth_m"])
            if depth is None:
                continue
            depth += 0.3
            bay = _make_bay(frame, side, row, xc, depth, vehicle, cfg)
            bay.width, bay.depth = width, depth
            if depth < vehicle.length + cfg["rear_clearance_m"] - cfg["max_protrusion_m"]:
                bay.goal, bay.decision = None, Decision.REJECT_OBSTRUCTED
                bay.detail = {"final_pose_only": "reject", "free_depth_m": round(depth, 2)}
            found.append(bay)
    return found


def _runs(values, gap):
    runs, current = [], []
    for v in values:
        if current and v - current[-1] > gap:
            runs.append(current)
            current = []
        current.append(v)
    return runs + ([current] if current else [])


def _bay_frame(frame, side, row, xc):
    mouth = to_world(frame, [(xc, side*row)])[0]
    return (float(mouth[0]), float(mouth[1]), wrap(frame[2] + side*math.pi/2))


def _make_bay(frame, side, row, xc, depth, vehicle, cfg):
    bay = _bay_frame(frame, side, row, xc)
    axle_depth = depth - cfg["rear_clearance_m"] - vehicle.rear
    goal = compose(bay, (axle_depth, 0.0, math.pi))
    return Bay(mouth=(bay[0], bay[1], frame[2]), side=side, goal=goal)
