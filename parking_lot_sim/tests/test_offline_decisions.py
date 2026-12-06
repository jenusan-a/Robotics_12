"""Offline decision harness: labels of the boundary variants, pairing, scoring and replay."""

from collections import defaultdict
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.integration.offline_decisions import CODE  # noqa: E402
from parking_system.wp4_evaluation import offline_decisions as harness  # noqa: E402
from parking_system.wp4_evaluation.offline_scenes import load_scenes, VARIANTS  # noqa: E402


def run(data, seed, methods=None, count=2):
    robot, settings = data[4], data[5]
    return list(harness.trials(*data, footprint=CODE.footprint(robot), pose=CODE.pose,
                               snapshot=CODE.snapshot, methods=methods or CODE.methods(settings),
                               count=count, seed=seed))


class OfflineDecisions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = load_scenes()
        cls.rows = run(cls.data, 19)

    def test_s5_zero_noise_matches_reference_prediction(self):
        for margin in harness.MARGINS:
            decisions = {r["method"]: r["accepted"] for r in self.rows
                         if r["scene"] == "S5" and r["noise"] == "zero"
                         and r["margin_m"] == margin}
            self.assertEqual(decisions, {"final_only": 1, "full_path": 0})

    def test_positive_control_is_not_reject_all(self):
        self.assertTrue(all(r["accepted"] for r in self.rows if r["scene"] == "S1"
                            and r["noise"] == "zero"))

    def test_independent_boundary_labels_are_conclusive(self):
        truth = self.data[3]["cases"]
        for case, expected in zip(VARIANTS,
                                  ("FEASIBLE", "FEASIBLE", "INFEASIBLE", "FEASIBLE", "INFEASIBLE")):
            with self.subTest(case=case):
                self.assertTrue(truth[case]["conclusive"])
                self.assertEqual(truth[case]["label"], expected)
        self.assertTrue(truth["B5"]["final_fits"])

    def test_trial_pairing_and_score(self):
        groups = defaultdict(list)
        for row in self.rows:
            groups[row["scene"], row["noise"], row["trial"]].append(row)
            self.assertFalse(row["unsafe_acceptance"] and row["unnecessary_rejection"])
            self.assertEqual(row["unsafe_acceptance"],
                             int(row["label"] == "INFEASIBLE" and row["accepted"]))
            self.assertEqual(row["unnecessary_rejection"],
                             int(row["label"] == "FEASIBLE" and not row["accepted"]))
        for rows in groups.values():
            self.assertEqual(len(rows), 4)
            for field in ("goal_dx_m", "goal_dy_m", "goal_dyaw_deg", "max_edge_shift_cells"):
                self.assertEqual(len({row[field] for row in rows}), 1)

    def test_same_seed_replays_and_third_method_plugs_in(self):
        scenes = self.data[0]
        subset = ({"S5": scenes["S5"]}, *self.data[1:])
        reject = {"always_reject": lambda *_: False}
        self.assertEqual(run(subset, 19, reject), run(subset, 19, reject))
        self.assertNotEqual([r["goal_dx_m"] for r in run(subset, 19, reject)],
                            [r["goal_dx_m"] for r in run(subset, 20, reject)])
        self.assertTrue(all(r["method"] == "always_reject" for r in run(subset, 19, reject)))


if __name__ == "__main__":
    unittest.main()
