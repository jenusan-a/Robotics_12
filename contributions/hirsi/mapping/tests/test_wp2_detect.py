import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests")]
from parking_system.common.geometry import Vehicle, compose
from parking_system.common.obstacle_map import ObstacleMap
from parking_system.wp2_space_assessment.assessment import assess
from parking_system.wp2_space_assessment.bay import Decision
from parking_system.wp2_space_assessment.detect import detect
from synthetic_lot import lot_map


class Detect(unittest.TestCase):
    def test_s3_found_and_rejected_for_no_turning_room(self):
        """The aisle obstacle must not be taken for the row, which used to hide the S3 bay."""
        cfg = json.loads((ROOT/"config/bay_assessment.json").read_text())
        case = next(c for c in json.loads((ROOT/"config/scene_ground_truth.json").read_text())["scenarios"]
                    if c["id"] == "S3")
        grid, vehicle = ObstacleMap(*lot_map()), Vehicle.load()
        pose = compose(case["spawn_rear_axle"], (4.0, 0.0, 0.0))
        bays = detect(grid, pose, pose[2], vehicle, cfg)
        bay = next((b for b in bays if math.dist(b.mouth[:2], case["center_m"]) < 3.0), None)
        self.assertIsNotNone(bay)
        assess(grid, bay, vehicle, cfg)
        self.assertEqual(bay.decision, Decision.REJECT_NO_TURNING_ROOM)


if __name__ == "__main__":
    unittest.main()
