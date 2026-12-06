"""Check that recorded runs stayed within the car's steering limit and turning radius.

For each run folder this converts the two front-wheel angles in run.csv into the
equivalent single (bicycle) steering angle, and measures the turning radius the car
actually drove from odometry speed and yaw rate. Both are reported per mission phase
and compared with the steering limit in config/limo.json, the minimum turning radius it
implies, and the planning radius in config/parking.json. Samples where the two front
wheels point in opposite directions are reported separately as mismatched wheel angles.
"""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

from .. import PROJECT_ROOT

MOVING_M_S = 0.2
TURNING_RAD_S = 0.02
RADIUS_TOLERANCE_M = 0.05
MISMATCH_RAD = 0.01


def bicycle_angle(left, right):
    """Equivalent centre steering angle of an Ackermann pair, from cot(d) = (cot(dl) + cot(dr)) / 2."""
    if abs(left) < 1e-4 or abs(right) < 1e-4 or (left > 0) != (right > 0):
        return 0.0
    return math.atan(2/(1/math.tan(left)+1/math.tan(right)))


def mismatched(left, right):
    """True when the front wheels turn in opposite directions, both by more than MISMATCH_RAD."""
    return abs(left) > MISMATCH_RAD and abs(right) > MISMATCH_RAD and (left > 0) != (right > 0)


def limits(robot_path=PROJECT_ROOT/"config/limo.json", parking_path=PROJECT_ROOT/"config/parking.json"):
    robot = json.loads(Path(robot_path).read_text())
    parking = json.loads(Path(parking_path).read_text())
    steering = robot["steering_limit_rad"]
    return {"steering_limit_rad": steering, "wheelbase_m": robot["wheelbase_m"],
            "min_radius_m": robot["wheelbase_m"]/math.tan(steering),
            "planning_radius_m": parking["planning_radius_m"]}


def analyse(folder, limit, radius_tolerance=RADIUS_TOLERANCE_M):
    phases = defaultdict(lambda: {"samples": 0, "max_steering_rad": 0.0, "over_limit": 0,
                                  "min_radius_m": math.inf, "below_min_radius": 0, "turning": 0,
                                  "mismatched": 0, "first_mismatch_s": None})
    with open(Path(folder)/"run.csv", newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                left, right = float(row["steering_left"]), float(row["steering_right"])
                v, w = float(row["odom_v"]), float(row["odom_yaw_rate"])
            except (KeyError, TypeError, ValueError):
                continue
            entry = phases[row.get("phase") or "unknown"]
            entry["samples"] += 1
            if mismatched(left, right):
                entry["mismatched"] += 1
                if entry["first_mismatch_s"] is None:
                    entry["first_mismatch_s"] = float(row["sim_s"])
            angle = abs(bicycle_angle(left, right))
            entry["max_steering_rad"] = max(entry["max_steering_rad"], angle)
            entry["over_limit"] += angle > limit["steering_limit_rad"]+1e-3
            if abs(v) >= MOVING_M_S and abs(w) >= TURNING_RAD_S:
                radius = abs(v/w)
                entry["turning"] += 1
                entry["min_radius_m"] = min(entry["min_radius_m"], radius)
                entry["below_min_radius"] += radius < limit["min_radius_m"]-radius_tolerance
    overall = {"samples": sum(p["samples"] for p in phases.values()),
               "max_steering_rad": max((p["max_steering_rad"] for p in phases.values()), default=0.0),
               "over_limit": sum(p["over_limit"] for p in phases.values()),
               "min_radius_m": min((p["min_radius_m"] for p in phases.values()), default=math.inf),
               "below_min_radius": sum(p["below_min_radius"] for p in phases.values()),
               "turning": sum(p["turning"] for p in phases.values()),
               "mismatched": sum(p["mismatched"] for p in phases.values()),
               "first_mismatch_s": min((p["first_mismatch_s"] for p in phases.values()
                                        if p["first_mismatch_s"] is not None), default=None)}
    return {"run": Path(folder).name, "overall": overall, "phases": dict(phases)}


def fmt(value, digits=2):
    return "-" if value is None or (isinstance(value, float) and math.isinf(value)) else f"{value:.{digits}f}"


def mismatch_cell(entry):
    if not entry["mismatched"]:
        return "0"
    return f"{entry['mismatched']} (first at {entry['first_mismatch_s']:.1f} s)"


def markdown(reports, limit, by_phase=False):
    lines = [f"Steering limit {limit['steering_limit_rad']:.2f} rad, so minimum turning radius "
             f"{limit['min_radius_m']:.2f} m; planning radius {limit['planning_radius_m']:.2f} m.", "",
             "| Run | Phase | Max steering (rad) | Samples over limit | Min driven radius (m) | "
             "Turning samples below min radius | Mismatched wheel angles |",
             "|---|---|---|---|---|---|---|"]
    for report in reports:
        rows = [("all", report["overall"])]
        if by_phase:
            rows += sorted(report["phases"].items())
        for phase, entry in rows:
            lines.append(f"| {report['run']} | {phase} | {fmt(entry['max_steering_rad'], 3)} | "
                         f"{entry['over_limit']}/{entry['samples']} | {fmt(entry['min_radius_m'])} | "
                         f"{entry['below_min_radius']}/{entry['turning']} | {mismatch_cell(entry)} |")
    return "\n".join(lines)


def finite(value):
    """A copy of a report with infinite numbers replaced by None, so it is strict JSON."""
    if isinstance(value, dict):
        return {key: finite(item) for key, item in value.items()}
    if isinstance(value, float) and math.isinf(value):
        return None
    return [finite(item) for item in value] if isinstance(value, list) else value


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+", type=Path, help="run folders containing run.csv")
    parser.add_argument("--phases", action="store_true", help="also break each run down by mission phase")
    parser.add_argument("--radius-tolerance", type=float, default=RADIUS_TOLERANCE_M,
                        help="metres a driven radius may fall below the minimum before it counts (default 0.05)")
    parser.add_argument("--json", type=Path, help="write the reports to this JSON file")
    args = parser.parse_args()
    limit = limits()
    reports = [analyse(folder, limit, args.radius_tolerance) for folder in args.runs]
    print(markdown(reports, limit, args.phases))
    if args.json:
        args.json.write_text(json.dumps(finite({"limits": limit, "runs": reports}), indent=1, allow_nan=False))


if __name__ == "__main__":
    main()
