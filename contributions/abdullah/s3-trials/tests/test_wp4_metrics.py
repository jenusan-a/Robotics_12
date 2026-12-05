import math
import unittest

from scripts.run_reference_trials import observation_pose
from test_wp1 import TRUTH, box, corners, overlap
from parking_system.common.geometry import Vehicle, compose
from parking_system.wp4_evaluation.metrics import decision_summary, motion_metrics


class EvaluationTests(unittest.TestCase):
    def test_s3_observation_envelope_is_clear(self):
        case = next(c for c in TRUTH["scenarios"] if c["id"] == "S3")
        vehicle = Vehicle.load()
        obstacles = [corners(b["car"]) for b in TRUTH["bays"]]
        obstacles.extend(box(*o["centre_m"], o["yaw_rad"], *o["size_m"][:2])
                         for o in TRUTH["obstacles"])
        for seed in range(10):
            pose = observation_pose(case, seed)
            centre = compose(pose, ((vehicle.front - vehicle.rear) / 2, 0, 0))
            body = box(*centre, vehicle.length, 2 * vehicle.steered_half_width)
            self.assertFalse(any(overlap(body, obstacle) for obstacle in obstacles), seed)

    def test_all_trials_stay_in_denominator(self):
        outcomes = [("ACCEPT", "REJECT"), ("REJECT", "ACCEPT"), ("REJECT", "MISSED"),
                    ("ACCEPT", "PENDING"), ("ACCEPT", "ACCEPT")]
        rows = [dict(method="test", expected=e, decision=d) for e, d in outcomes]
        result, = decision_summary(rows)
        self.assertEqual(result, dict(method="test", trials=5, reference_accepts=3,
                                      reference_rejects=2, correct=1, unsafe_accepts=1,
                                      unnecessary_rejects=1, unresolved=1, missed=1))

    def test_contact_during_attempt_and_wrapped_final_heading(self):
        samples = [dict(time_s=i, x_m=i, y_m=0, yaw_rad=-math.pi, clearance_m=0.2,
                        contact=int(i == 1)) for i in range(3)]
        metrics = motion_metrics(samples, (2, 0, math.pi), 0.1, 0.1, 0.1, 10)
        self.assertEqual((metrics["success"], metrics["collision"], metrics["duration_s"]), (0, 1, 2))
        self.assertAlmostEqual(metrics["heading_error_rad"], 0)
        with self.assertRaises(ValueError):
            motion_metrics(samples[::-1], (2, 0, math.pi), 0.1, 0.1, 0.1, 10)
