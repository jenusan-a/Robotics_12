"""Speed and steering limits applied by the motion guard; offline."""

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.wp6_control.safety import limit_command


class CommandLimitTests(unittest.TestCase):
    def test_speed_and_steering_guard(self):
        for v in (-5.0, -0.4, 0.0, 0.4, 5.0):
            for w in (-10.0, 0.0, 10.0):
                a, b = limit_command(v, w, .75, .4, .22)
                self.assertLessEqual(a, .75)
                self.assertGreaterEqual(a, -.4)
                self.assertLessEqual(abs(b), abs(a)*.22+1e-12)
        self.assertEqual(limit_command(math.nan, 1, .75, .4, .22), (0.0, 0.0))
        self.assertEqual(limit_command(0, 1, .75, .4, .22), (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
