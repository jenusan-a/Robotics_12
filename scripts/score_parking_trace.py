"""Score a recorded manoeuvre against the agreed parking tolerances."""

import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp4_evaluation.metrics import motion_metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--goal", nargs=3, type=float, required=True, metavar=("X", "Y", "YAW"))
    for name in ("position-tol-m", "heading-tol-rad", "min-clearance-m", "time-limit-s"):
        parser.add_argument("--" + name, type=float, required=True)
    args = parser.parse_args()
    with args.trace.open(newline="") as stream:
        result = motion_metrics(list(csv.DictReader(stream)), args.goal, args.position_tol_m,
                                args.heading_tol_rad, args.min_clearance_m, args.time_limit_s)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
