"""Offline unit tests for the ROS-free WP6 GuardPolicy braking and authorization logic."""

import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.common.geometry import Point
from parking_system.wp6_control.guard import GuardPolicy

TOPICS = ("/scan", "/scan_low_front", "/scan_low_rear")


class GuardPolicyTests(unittest.TestCase):
    def setUp(self):
        settings = json.loads((ROOT/"config/parking.json").read_text())
        robot = json.loads((ROOT/"config/limo.json").read_text())
        self.policy = GuardPolicy.from_configs(settings, robot)
        self.pose = Point(0.0, 0.0, 0.0, 0.0)

    def _feed_clear(self, stamp, wall_x=25.0):
        pts = np.array([[wall_x, -1.0], [wall_x, 0.0], [wall_x, 1.0]], dtype=float)
        empty = np.zeros((0, 2), dtype=float)
        self.policy.record_scan("/scan", stamp, pts, track_moving=True)
        self.policy.record_scan("/scan_low_front", stamp, empty)
        self.policy.record_scan("/scan_low_rear", stamp, empty)

    def test_missing_or_stale_inputs_stop_vehicle(self):
        dec = self.policy.step(1.0, None, -math.inf, None, 0.0, 0.0, -math.inf, required_topics=TOPICS)
        self.assertEqual((dec.v, dec.w, dec.status, dec.changed, dec.warn),
                         (0.0, 0.0, "waiting_for_command_or_odometry", True, False))
        dec = self.policy.step(1.05, (0.8, 0.0), 1.05, self.pose, 0.0, 0.0, 1.05, required_topics=TOPICS)
        self.assertEqual(dec.status, "waiting_for_current_scan_transforms")

    def test_zero_nan_and_opposing_speed_guards(self):
        self._feed_clear(1.0)
        dec = self.policy.step(1.0, (0.0, 0.0), 1.0, self.pose, 0.0, 0.0, 1.0, required_topics=TOPICS)
        self.assertEqual(dec.status, "commanded_stop")

        dec = self.policy.step(1.05, (0.8, 0.0), 1.05, self.pose, float("nan"), 0.0, 1.05, required_topics=TOPICS)
        self.assertEqual(dec.status, "invalid_odometry")

        dec = self.policy.step(1.10, (-0.4, 0.0), 1.10, self.pose, 0.25, 0.0, 1.10, required_topics=TOPICS)
        self.assertEqual(dec.status, "stopping_before_reverse")
        self.assertEqual((dec.v, dec.w), (0.0, 0.0))

    def test_acceleration_ramp_curvature_clamp_and_braking_stop(self):
        self._feed_clear(1.0, wall_x=25.0)
        dec = self.policy.step(1.0, (1.5, 0.9), 1.0, self.pose, 0.0, 0.0, 1.0, required_topics=TOPICS)
        self.assertEqual(dec.status, "motion_clear")
        self.assertAlmostEqual(dec.v, 0.042, places=6)
        self.assertAlmostEqual(abs(dec.w / dec.v), self.policy.curvature, places=6)
        saved_curve = self.policy.issued_curve

        # Close wall ahead triggers braking_clearance, warns once, and preserves issued_curve
        self._feed_clear(1.05, wall_x=2.4)
        stop1 = self.policy.step(1.05, (1.0, 0.1), 1.05, self.pose, 0.45, 0.0, 1.05, required_topics=TOPICS)
        self.assertEqual((stop1.v, stop1.w, stop1.status, stop1.warn), (0.0, 0.0, "braking_clearance", True))
        self.assertEqual(self.policy.issued, 0.0)
        self.assertEqual(self.policy.issued_curve, saved_curve)

        stop2 = self.policy.step(1.10, (1.0, 0.1), 1.10, self.pose, 0.45, 0.0, 1.10, required_topics=TOPICS)
        self.assertEqual((stop2.status, stop2.changed, stop2.warn), ("braking_clearance", False, False))

    def test_contact_latches_stop(self):
        c1 = self.policy.record_contact()
        self.assertEqual((c1.status, c1.changed, c1.warn), ("chassis_contact", True, True))
        self._feed_clear(2.0, wall_x=25.0)
        c2 = self.policy.step(2.0, (0.6, 0.0), 2.0, self.pose, 0.0, 0.0, 2.0, required_topics=TOPICS)
        self.assertEqual((c2.v, c2.status, c2.changed, c2.warn), (0.0, "chassis_contact", False, False))


if __name__ == "__main__":
    unittest.main()
