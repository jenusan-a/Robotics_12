"""Compare parking decisions on paired offline reference-map inputs."""

import argparse
import csv
import json
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from synthetic_lot import lot_map
from parking_system.common.geometry import Vehicle, compose
from parking_system.common.obstacle_map import ObstacleMap
from parking_system.wp2_space_assessment.assessment import assess
from parking_system.wp2_space_assessment.detect import detect
from parking_system.wp2_space_assessment.footprint import final_pose_check
from parking_system.wp4_evaluation.metrics import decision_summary


def observation_pose(case, seed):
    rng = random.Random(seed)
    # Observe from four metres along the aisle, with paired offsets in metres.
    forward, lateral = 4 + rng.uniform(-0.25, 0.25), rng.uniform(-0.1, 0.1)
    if case["kind"] == "restricted_lane":
        # S3 leaves a three-metre passage on the right of the aisle obstacle.
        lateral -= 2.0
    return compose(case["spawn_rear_axle"], (forward, lateral, 0))


def compare_case(grid, vehicle, cfg, case, seed):
    pose = observation_pose(case, seed)
    candidates = detect(grid, pose, pose[2], vehicle, cfg)
    cx, cy = case["center_m"]
    # Associate detections with the scored bay only after the detector has run.
    matches = [b for b in candidates if abs(b.mouth[0] - cx) <= case["opening_width_m"]/2
               and (b.mouth[1] - pose[1]) * (cy - pose[1]) > 0]
    bay = min(matches, key=lambda b: abs(b.mouth[0] - cx), default=None)
    baseline = full = "MISSED"
    reason = "no matching candidate"
    if bay is not None:
        if bay.goal is None:
            baseline = full = "REJECT" if bay.decision.is_reject else "PENDING"
            reason = bay.decision.value
        else:
            fits, occupied, _ = final_pose_check(grid, bay, vehicle, cfg)
            baseline = "ACCEPT" if fits else ("REJECT" if occupied else "PENDING")
            decision = assess(grid, bay, vehicle, cfg)
            full = "REJECT" if decision.is_reject else ("ACCEPT" if decision.value == "accept" else "PENDING")
            reason = decision.value
    for method, verdict in (("footprint", baseline), ("wp2", full)):
        detail = reason if method == "wp2" or bay is None or bay.goal is None else "final_pose_check"
        yield dict(case=case["id"], seed=seed, x_m=pose[0], y_m=pose[1], yaw_rad=pose[2],
                   expected=case["expected"], method=method, decision=verdict, reason=detail)


def write_csv(path, rows):
    rows = list(rows)
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=10, help="paired seeds per bay")
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--output", type=Path, default=ROOT / "results/reference")
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    cases = json.loads((ROOT / "config/scene_ground_truth.json").read_text())["scenarios"]
    cfg = json.loads((ROOT / "config/bay_assessment.json").read_text())
    grid, vehicle = ObstacleMap(*lot_map()), Vehicle.load()
    rows = [row for case in cases for seed in range(args.first_seed, args.first_seed + args.trials)
            for row in compare_case(grid, vehicle, cfg, case, seed)]
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "trials.csv", rows)
    write_csv(args.output / "summary.csv", decision_summary(rows))
    print((args.output / "summary.csv").read_text(), end="")


if __name__ == "__main__":
    main()
