"""Static harness contract, using the real v0.7.4 release code and worlds."""
from collections import defaultdict
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import offline_decisions as harness
from offline_geometry import load_scenes, VARIANTS
from reference_labels import RELEASE


class OfflineDecisions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        with ZipFile(RELEASE) as archive:
            cls.core, cls.point = harness.release_core(archive, tmp.name)
            cls.data = load_scenes(archive)
        cls.rows = list(harness.trials(*cls.data, cls.core, cls.point, count=2, seed=19))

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
        scenes, worlds, cars, labels, robot, settings = self.data
        subset = ({"S5": scenes["S5"]}, worlds, cars, labels, robot, settings)

        def run(seed):
            return list(harness.trials(*subset, self.core, self.point, count=2, seed=seed,
                                       methods={"always_reject": lambda *_: False}))
        self.assertEqual(run(19), run(19))
        self.assertNotEqual([r["goal_dx_m"] for r in run(19)],
                            [r["goal_dx_m"] for r in run(20)])
        self.assertTrue(all(r["method"] == "always_reject" for r in run(19)))


if __name__ == "__main__":
    unittest.main()
