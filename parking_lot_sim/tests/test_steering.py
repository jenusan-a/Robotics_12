"""Steering check: equivalent steering angle and driven turning radius from run.csv."""

import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

from parking_system.wp4_evaluation import steering

LIMIT = {"steering_limit_rad": 0.45, "wheelbase_m": 1.865, "min_radius_m": 1.865/math.tan(0.45),
         "planning_radius_m": 4.75}


def ackermann(angle, wheelbase=1.865, track=1.3):
    radius = wheelbase/math.tan(angle)
    return math.atan(wheelbase/(radius-track/2)), math.atan(wheelbase/(radius+track/2))


def write_rows(folder, rows):
    with open(folder/"run.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sim_s", "phase", "steering_left", "steering_right", "odom_v", "odom_yaw_rate"])
        writer.writerows(rows)


class SteeringCheckTests(unittest.TestCase):
    def test_bicycle_angle_recovers_the_centre_angle_of_an_ackermann_pair(self):
        for angle in (0.1, 0.3, 0.45):
            inner, outer = ackermann(angle)
            self.assertGreater(inner, angle)
            self.assertAlmostEqual(steering.bicycle_angle(inner, outer), angle, places=9)

    def test_straight_or_inconsistent_wheels_count_as_zero(self):
        self.assertEqual(steering.bicycle_angle(0.0, 0.0), 0.0)
        self.assertEqual(steering.bicycle_angle(0.2, -0.2), 0.0)

    def test_limits_follow_the_robot_and_planning_config(self):
        limit = steering.limits()
        self.assertAlmostEqual(limit["min_radius_m"], limit["wheelbase_m"]/math.tan(limit["steering_limit_rad"]))
        self.assertGreater(limit["planning_radius_m"], limit["min_radius_m"])

    def test_counts_samples_over_the_limit_and_below_the_minimum_radius(self):
        inner_ok, outer_ok = ackermann(0.40)
        inner_bad, outer_bad = ackermann(0.50)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_rows(folder, [
                [0.1, "executing_survey", inner_ok, outer_ok, 1.0, 1.0/4.5],
                [0.2, "executing_survey", inner_bad, outer_bad, 1.0, 1.0/3.0],
                [0.3, "executing_parking", 0.0, 0.0, -0.5, 0.0],
                [0.4, "executing_parking", 0.0, 0.0, 0.05, 0.5],
            ])
            report = steering.analyse(folder, LIMIT)
        overall, survey = report["overall"], report["phases"]["executing_survey"]
        self.assertEqual(overall["samples"], 4)
        self.assertEqual(overall["over_limit"], 1)
        self.assertAlmostEqual(overall["max_steering_rad"], 0.50, places=6)
        self.assertEqual(survey["turning"], 2)
        self.assertAlmostEqual(survey["min_radius_m"], 3.0)
        self.assertEqual(overall["below_min_radius"], 1)
        self.assertEqual(report["phases"]["executing_parking"]["turning"], 0)

    def test_markdown_lists_overall_and_phase_rows(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_rows(folder, [[0.1, "executing_survey", 0.0, 0.0, 1.0, 0.0]])
            report = steering.analyse(folder, LIMIT)
        table = steering.markdown([report], LIMIT, by_phase=True)
        self.assertIn("| all |", table)
        self.assertIn("| executing_survey |", table)
        self.assertIn("3.86 m", table)

    def test_wheels_turned_in_opposite_directions_are_flagged(self):
        self.assertTrue(steering.mismatched(0.2, -0.2))
        self.assertFalse(steering.mismatched(0.2, 0.18))
        self.assertFalse(steering.mismatched(0.005, -0.005))
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_rows(folder, [
                [0.1, "executing_survey", 0.0, 0.0, 1.0, 0.0],
                [0.2, "executing_survey", 0.3, -0.25, 1.0, 0.0],
                [0.3, "executing_parking", -0.6, 0.6, -0.5, 0.0],
                [0.4, "executing_parking", 0.002, -0.003, -0.5, 0.0],
            ])
            report = steering.analyse(folder, LIMIT)
        overall = report["overall"]
        self.assertEqual(overall["mismatched"], 2)
        self.assertAlmostEqual(overall["first_mismatch_s"], 0.2)
        self.assertEqual(report["phases"]["executing_parking"]["first_mismatch_s"], 0.3)
        self.assertEqual(overall["over_limit"], 0)
        table = steering.markdown([report], LIMIT)
        self.assertIn("| 2 (first at 0.2 s) |", table)

    def test_radius_tolerance_decides_which_turns_count_below_the_minimum(self):
        radius = LIMIT["min_radius_m"]-0.08
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_rows(folder, [[0.1, "executing_survey", 0.0, 0.0, 1.0, 1.0/radius]])
            default = steering.analyse(folder, LIMIT)
            loose = steering.analyse(folder, LIMIT, radius_tolerance=0.1)
        self.assertEqual(default["overall"]["below_min_radius"], 1)
        self.assertEqual(loose["overall"]["below_min_radius"], 0)

    def test_json_writes_null_for_a_run_without_turns(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_rows(folder, [[0.1, "executing_survey", 0.0, 0.0, 1.0, 0.0]])
            report = steering.analyse(folder, LIMIT)
        self.assertEqual(report["overall"]["min_radius_m"], math.inf)
        text = json.dumps(steering.finite({"limits": LIMIT, "runs": [report]}), allow_nan=False)
        self.assertNotIn("Infinity", text)
        self.assertIsNone(json.loads(text)["runs"][0]["overall"]["min_radius_m"])


if __name__ == "__main__":
    unittest.main()
