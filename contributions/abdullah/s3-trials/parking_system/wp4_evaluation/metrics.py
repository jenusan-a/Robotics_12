"""Scores for paired decision trials and recorded parking manoeuvres."""

from collections import defaultdict
from math import atan2, cos, hypot, isfinite, sin


def decision_summary(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row["method"]].append(row)
    for method, trials in groups.items():
        unsafe = sum(r["expected"] == "REJECT" and r["decision"] == "ACCEPT" for r in trials)
        unnecessary = sum(r["expected"] == "ACCEPT" and r["decision"] == "REJECT" for r in trials)
        yield dict(method=method, trials=len(trials),
                   reference_rejects=sum(r["expected"] == "REJECT" for r in trials),
                   reference_accepts=sum(r["expected"] == "ACCEPT" for r in trials),
                   correct=sum(r["expected"] == r["decision"] for r in trials),
                   unsafe_accepts=unsafe, unnecessary_rejects=unnecessary,
                   unresolved=sum(r["decision"] == "PENDING" for r in trials),
                   missed=sum(r["decision"] == "MISSED" for r in trials))


def motion_metrics(samples, goal, position_tol, heading_tol, clearance_limit, time_limit):
    """Score one complete recorded attempt in metres, radians and simulation seconds."""
    if not samples or len(goal) != 3 or not all(isfinite(v) for v in goal):
        raise ValueError("A complete trace and a finite rear-axle goal are required")
    limits = (position_tol, heading_tol, clearance_limit, time_limit)
    if any(not isfinite(v) or v < 0 for v in limits):
        raise ValueError("Limits must be finite and non-negative")
    times = []
    clearances = []
    contacts = []
    for row in samples:
        t, x, y, yaw, clearance = (float(row[k]) for k in
                                    ("time_s", "x_m", "y_m", "yaw_rad", "clearance_m"))
        if not all(isfinite(v) for v in (t, x, y, yaw, clearance)) or (times and t <= times[-1]):
            raise ValueError("Trace requires finite measurements and strictly increasing time")
        if str(row["contact"]) not in ("0", "1"):
            raise ValueError("contact must be 0 or 1")
        times.append(t)
        clearances.append(clearance)
        contacts.append(int(row["contact"]))
    duration = times[-1] - times[0]
    error = hypot(x - goal[0], y - goal[1])
    angle = abs(atan2(sin(yaw - goal[2]), cos(yaw - goal[2])))
    success = (error <= position_tol and angle <= heading_tol and duration <= time_limit
               and min(clearances) >= clearance_limit and not any(contacts))
    return dict(duration_s=duration, position_error_m=error, heading_error_rad=angle,
                minimum_clearance_m=min(clearances), collision=int(any(contacts)), success=int(success))
