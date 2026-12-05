import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.common.geometry import Vehicle
from parking_system.wp1_simulation import generate_lot

ROBOT = json.loads((ROOT/"config/limo.json").read_text())
TRUTH = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
DESIGN = json.loads((ROOT/"config/lot_design.json").read_text())


def box(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c*a*length/2 - s*b*width/2, y + s*a*length/2 + c*b*width/2)
                     for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def corners(car):
    x, y, _ = car["position_m"]
    length, width, _ = car["envelope_m"]
    c, s = math.cos(car["yaw_rad"]), math.sin(car["yaw_rad"])
    return np.array([(x + c*a*length/2 - s*b*width/2, y + s*a*length/2 + c*b*width/2)
                     for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])


def overlap(a, b):
    for poly in (a, b):
        for p, q in zip(poly, np.roll(poly, -1, axis=0)):
            axis = (q[1] - p[1], p[0] - q[0])
            if (a @ axis).max() <= (b @ axis).min() or (b @ axis).max() <= (a @ axis).min():
                return False
    return True


class WP1(unittest.TestCase):
    def test_world_matches_its_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            shutil.copytree(ROOT/"config", tmp/"config")
            shutil.copytree(ROOT/"models/lot_assets", tmp/"models/lot_assets")
            (tmp/"worlds").mkdir()
            generate_lot.generate(tmp)
            for name in ("worlds/parking_lot.sdf", "config/scene_ground_truth.json",
                         "config/lot_design.json"):
                self.assertEqual((tmp/name).read_bytes(), (ROOT/name).read_bytes(), f"{name}: regenerate the world")

    def test_fully_occupied_world_matches_its_config(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            inputs = ("config/lot_design.json", "config/limo.json", "models/lot_assets/scene_template.sdf")
            for name in inputs:
                target = root / name
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / name, target)
            (root / "worlds").mkdir()

            generate_lot.generate(root, fully_occupied=True)

            for name in ("worlds/fully_occupied.sdf", "config/fully_occupied_ground_truth.json"):
                with self.subTest(name=name):
                    output = root / name
                    self.assertTrue(output.is_file(), f"Generator did not write {name}")
                    self.assertTrue(output.read_bytes() == (ROOT / name).read_bytes(),
                                    f"{name}: regenerate the fully occupied world")

    def test_fully_occupied_world(self):
        truth = json.loads((ROOT/"config/fully_occupied_ground_truth.json").read_text())
        world = ET.parse(ROOT/"worlds/fully_occupied.sdf").getroot().find("world")
        robot_width = ROBOT["footprint_size_m"][1]
        self.assertEqual(truth["scenarios"], [])
        self.assertEqual(truth["obstacles"], [])
        self.assertEqual(truth["parked_car_count"], truth["bay_count"])
        self.assertEqual({b["id"] for b in truth["bays"]},
                         {m.get("name") for m in world.findall("model") if m.get("name").startswith("car_")})
        for row in ("north", "south", "inner_north", "inner_south"):
            spans = []
            for bay in (b for b in truth["bays"] if b["row"] == row):
                model = world.find(f"model[@name='{bay['id']}']")
                x, y, _, _, _, yaw = map(float, model.findtext("pose").split())
                size = model.findtext(".//collision[@name='parked_vehicle_envelope']/geometry/box/size")
                length, width, _ = map(float, size.split())
                rect = box(x, y, yaw, length, width)
                spans.append((min(rect[:, 0]), max(rect[:, 0])))
                for lane in DESIGN["aisle_rear_y_m"]:
                    self.assertTrue(max(rect[:, 1]) < lane - robot_width/2 or
                                    min(rect[:, 1]) > lane + robot_width/2)
            spans.sort()
            self.assertGreater(len(spans), 1)
            for left, right in zip(spans, spans[1:]):
                gap = right[0] - left[1]
                self.assertGreater(gap, 0)
                self.assertLess(gap, robot_width)
            if row in ("north", "south"):
                np.testing.assert_allclose([spans[0][0], spans[-1][1]], DESIGN["row_car_range_x_m"])

    def test_steering_matches_robot_config(self):
        world = ET.parse(ROOT/"worlds/parking_lot.sdf").getroot()
        plugin = world.find(".//plugin[@name='gz::sim::systems::AckermannSteering']")
        self.assertAlmostEqual(float(plugin.findtext("wheel_base")), ROBOT["wheelbase_m"], places=6)
        self.assertAlmostEqual(float(plugin.findtext("steering_limit")), ROBOT["steering_limit_rad"], places=6)

    def test_scene_is_valid(self):
        cars = {b["id"]: corners(b["car"]) for b in TRUTH["bays"]}
        boxes = list(cars.values())
        for i, a in enumerate(boxes):
            self.assertFalse(any(overlap(a, b) for b in boxes[i + 1:]), "parked cars overlap")
        kerb = DESIGN["outer_bounds_xyxy_m"][3] - DESIGN["wall_thickness_m"]/2 - DESIGN["curb_width_m"]
        self.assertLess(max(abs(c[1]) for box in boxes for c in box), kerb, "car past the kerb")
        for case in TRUTH["scenarios"]:
            left, right = (cars[name] for name in case["boundary_models"])
            if case.get("boundary_tilt_deg"):
                self.assertLess(case["back_gap_m"], ROBOT["footprint_size_m"][1], case["id"])
            else:
                self.assertAlmostEqual(right[:, 0].min() - left[:, 0].max(), case["opening_width_m"],
                                       delta=0.01, msg=case["id"])

    def test_case_spawns_are_clear(self):
        vehicle = Vehicle.load()
        centre = (vehicle.front - vehicle.rear)/2
        solid = [corners(b["car"]) for b in TRUTH["bays"]]
        solid += [box(*o["centre_m"], o["yaw_rad"], *o["size_m"][:2]) for o in TRUTH["obstacles"]]
        for case in TRUTH["scenarios"]:
            x, y, yaw = case["spawn_rear_axle"]
            robot = box(x + centre*math.cos(yaw), y + centre*math.sin(yaw), yaw, vehicle.length, 2*vehicle.half_width)
            self.assertFalse(any(overlap(robot, b) for b in solid), f"{case['id']}: spawn not clear")


if __name__ == "__main__":
    unittest.main()
