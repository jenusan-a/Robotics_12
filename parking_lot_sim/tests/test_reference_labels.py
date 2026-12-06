"""Independent reference labeller: geometry primitives and the benchmark labels."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp4_evaluation.reference_labels import (  # noqa: E402
    Box, OpeningScene, advance, enclosure, label, opening_margin, reader, signed_separation, sweep_clear,
)


class ReferenceLabelTests(unittest.TestCase):
    def test_signed_separation_includes_diagonal_distance_and_penetration(self):
        car = Box(0, 0, 1, 1)
        self.assertAlmostEqual(signed_separation(car, Box(3, 3, 1, 1)), math.sqrt(2))
        self.assertAlmostEqual(signed_separation(car, Box(1.5, 0, 1, 1)), -0.5)

    def test_opening_margin_known_widths(self):
        for width, expected in ((3.00, 0.68), (2.20, -0.12)):
            with self.subTest(width=width):
                y = width / 2 + 0.5
                obstacles = {"car_right": [Box(0, -y, 2, 0.5)],
                             "car_left": [Box(0, y, 2, 0.5)]}
                result = opening_margin(OpeningScene(Box(0, 0, 1.5, 1.06), obstacles, 0.10))
                self.assertAlmostEqual(result["opening_margin_m"], expected)
                self.assertEqual(result["limiting_models"], ["car_left", "car_right"])

    def test_taper_is_measured_over_the_parked_length(self):
        # The sloping edge is y = 2.5 - x over the entire footprint.
        obstacles = {"car_left": [Box(0.5, 3.0, 3, math.sqrt(0.5), -math.pi/4)],
                     "car_right": [Box(0, -1, 3, 1)],
                     "outside_footprint": [Box(3, 0.2, 0.25, 0.25)]}
        result = opening_margin(OpeningScene(Box(0, 0, 1, 1.06), obstacles, 0.10))
        self.assertAlmostEqual(result["available_opening_width_m"], 1.5)
        self.assertEqual(result["limiting_models"], ["car_left", "car_right"])

    def test_quarter_turn_uses_rear_axle_radius(self):
        pose = advance((0, 0, 0), math.pi * 2, 0.25)
        for actual, expected in zip(pose, (4, 4, math.pi / 2)):
            self.assertAlmostEqual(actual, expected)

    def test_arc_can_be_retraced_in_reverse(self):
        initial = (1, -2, 0.3)
        staging = advance(initial, 5, -0.2)
        for actual, expected in zip(advance(staging, -5, -0.2), initial):
            self.assertAlmostEqual(actual, expected)

    def test_sweep_checks_between_clear_endpoints(self):
        obstacle = Box(2, 0, 0.05, 0.05)
        self.assertFalse(sweep_clear((0, 0, 0), 4, 0, 0, 0.2, 0.2, [obstacle], 0.1))
        self.assertTrue(sweep_clear((0, 0, 0), 4, 0, 0, 0.2, 0.2, [Box(2, 1, 0.05, 0.05)], 0.1))

    def test_enclosure_requires_continuous_barrier_and_outside_start(self):
        ring = [(-2, -2), (2, -2), (2, 2), (-2, 2)]
        walls = [Box(0, y, 2, 0.1) for y in (-2, 2)]
        walls += [Box(x, 0, 0.1, 2) for x in (-2, 2)]
        self.assertTrue(enclosure(ring, (0, 0), (0, 4), walls, 0.25))
        self.assertFalse(enclosure(ring, (0, 0), (0, 4), walls[:3], 0.25))
        self.assertFalse(enclosure(ring, (0, 0), (0, 1), walls, 0.25))

    def test_benchmark_separates_final_fit_from_entry(self):
        result = label(reader())
        cases = {name: case for name, case in result["cases"].items() if name.startswith("S")}
        self.assertLess(cases["S3"]["opening_margin_m"], 0)
        self.assertEqual(set(cases), {f"S{i}" for i in range(1, 7)})
        self.assertEqual({name for name, case in cases.items() if case["final_fits"]},
                         {"S1", "S5", "S6"})
        self.assertEqual(cases["S5"]["reason"], "closed_approach_barrier")
        self.assertTrue(all(case["conclusive"] for case in cases.values()))
        for name in ("S1", "S6"):
            entry = cases[name]["reverse_entry"]
            self.assertGreaterEqual(entry["turn_radius_m"], result["minimum_turn_radius_m"])


if __name__ == "__main__":
    unittest.main()
