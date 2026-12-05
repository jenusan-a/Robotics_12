"""Static routes from spawn through staging into the bay for B1, B2 and B4."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.wp4_evaluation import reference_labels as ref  # noqa: E402
from parking_system.wp4_evaluation.staging_reachability import audit, certify, quarter_turn_width  # noqa: E402


class StagingReachability(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = audit()

    def test_all_routes_and_entries_have_certified_clearance(self):
        for case, result in self.report["cases"].items():
            with self.subTest(case=case):
                for leg in ("to_staging", "into_bay"):
                    self.assertGreater(result[leg]["continuous_lower_bound_m"], 0.10)

    def test_clearance_steering_and_endpoint_failures(self):
        geometry = (0.5, 0.5, 0.0, 4.0)
        with self.assertRaisesRegex(ValueError, "clearance"):
            certify((0, 0, 0), (2, 0, 0), [(2, 0)], [ref.Box(1, 0, 0.1, 0.1)], *geometry)
        with self.assertRaisesRegex(ValueError, "steering"):
            certify((0, 0, 0), (0, 0, 0), [(1, 1)], [], *geometry)
        with self.assertRaisesRegex(ValueError, "endpoint"):
            certify((0, 0, 0), (3, 0, 0), [(2, 0)], [], *geometry)

    def test_single_quarter_turn_does_not_fit_the_b4_strip(self):
        aisle = self.report["aisle"]
        self.assertAlmostEqual(aisle["available_strip_m"], 4.0665, delta=0.02)
        self.assertGreater(aisle["forward_turn_m"], aisle["available_strip_m"])
        self.assertGreater(aisle["reverse_turn_m"], aisle["available_strip_m"])

    def test_quarter_turn_width_for_point_robot(self):
        self.assertAlmostEqual(quarter_turn_width(4, 0, 0, 0, 1, 0.1), 4.2)
        self.assertAlmostEqual(quarter_turn_width(4, 0, 0, 0, -1, 0.1), 4.2)


if __name__ == "__main__":
    unittest.main()
