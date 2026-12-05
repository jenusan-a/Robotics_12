"""Nav2 parameters used by the parking launch, and the robot model they assume; offline."""

import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.wp3_manoeuvre.navigation_config import parameters

ROBOT = json.loads((ROOT/"config/limo.json").read_text())
SETTINGS = json.loads((ROOT/"config/parking.json").read_text())


def costmap(exploration):
    return parameters(ROBOT, SETTINGS, exploration)["global_costmap"]["global_costmap"]["ros__parameters"]


def padded_corners(layer):
    padding = layer["footprint_padding"]
    return [(x+math.copysign(padding, x), y+math.copysign(padding, y))
            for x, y in json.loads(layer["footprint"])]


class NavigationConfigTests(unittest.TestCase):
    def test_inflation_covers_the_padded_rear_axle_footprint(self):
        for exploration in (False, True):
            with self.subTest(exploration=exploration):
                layer = costmap(exploration)
                circumscribed = max(math.hypot(x, y) for x, y in padded_corners(layer))
                self.assertGreaterEqual(layer["inflation_layer"]["inflation_radius"], circumscribed)

    def test_inflation_cost_is_nonzero_at_the_circumscribed_radius(self):
        for exploration in (False, True):
            with self.subTest(exploration=exploration):
                layer = costmap(exploration)
                corners = padded_corners(layer)
                circumscribed = max(math.hypot(x, y) for x, y in corners)
                # For this axis-aligned rectangle around the rear axle, the
                # closest side determines Nav2's inscribed radius.
                inscribed = min(min(abs(x) for x, _ in corners), min(abs(y) for _, y in corners))
                scaling = layer["inflation_layer"]["cost_scaling_factor"]
                self.assertGreater(int(252*math.exp(-scaling*(circumscribed-inscribed))), 0)

    def test_exploration_plans_over_the_mission_planning_map(self):
        self.assertEqual(costmap(False)["static_layer"]["map_topic"], "/navigation_map")
        explore = costmap(True)
        self.assertEqual(explore["static_layer"]["map_topic"], "/parking/planning_map")
        self.assertEqual(explore["global_frame"], SETTINGS.get("mission_frame", "odom"))
        for frame in ("odom", "map"):
            layer = parameters(ROBOT, {**SETTINGS, "mission_frame": frame}, True)
            self.assertEqual(layer["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"], frame)
        self.assertNotIn("obstacle_layer", explore["plugins"])

    def test_planner_respects_the_vehicle_turning_limit(self):
        # A geometrically clear path is only usable if the car can steer it.
        physical = ROBOT["wheelbase_m"]/math.sin(ROBOT["steering_limit_rad"])
        self.assertGreaterEqual(SETTINGS["planning_radius_m"], physical)
        for exploration in (False, True):
            with self.subTest(exploration=exploration):
                planner = parameters(ROBOT, SETTINGS, exploration)["planner_server"]["ros__parameters"]
                grid_based = planner["GridBased"]
                self.assertEqual(grid_based["motion_model_for_search"], "REEDS_SHEPP")
                self.assertEqual(grid_based["minimum_turning_radius"], SETTINGS["planning_radius_m"])

    def test_footprint_matches_the_rear_axle_reference(self):
        layer = costmap(False)
        self.assertEqual(layer["robot_base_frame"], "rear_axle")
        footprint = json.loads(layer["footprint"])
        cx = sum(p[0] for p in footprint)/4-ROBOT["wheelbase_m"]/2
        self.assertAlmostEqual(cx, ROBOT["footprint_center_offset_m"][0])
        urdf = ET.parse(ROOT/"urdf/parking_robot.urdf").getroot()
        joint = urdf.find("joint[@name='rear_axle_fixed']")
        self.assertEqual(joint.find("parent").get("link"), "rear_axle")
        self.assertEqual(joint.find("child").get("link"), "base_footprint")
        self.assertAlmostEqual(float(joint.find("origin").get("xyz").split()[0]), ROBOT["wheelbase_m"]/2)
        for world in (ROOT/"worlds").glob("*.sdf"):
            drive = ET.parse(world).getroot().find(".//plugin[@name='gz::sim::systems::AckermannSteering']")
            self.assertEqual(drive.findtext("child_frame_id"), "rear_axle")
            self.assertEqual(drive.findtext("left_joint"), "rear_left_wheel_joint")
            self.assertEqual(drive.findtext("right_joint"), "rear_right_wheel_joint")

    def test_wheel_axes_encode_positive_roll_towards_model_x(self):
        for world in (ROOT/"worlds").glob("*.sdf"):
            robot = ET.parse(world).getroot().find("world/model[@name='parking_robot']")
            radius = robot.findtext("plugin[@name='gz::sim::systems::AckermannSteering']/wheel_radius")
            self.assertGreater(float(radius), 0)
            for end in ("front", "rear"):
                for side in ("left", "right"):
                    axis = robot.find(f"joint[@name='{end}_{side}_wheel_joint']").find("axis/xyz")
                    # omega=(0,+1,0); contact r=(0,0,-R) gives surface
                    # velocity (-R,0,0), hence no-slip body velocity (+R,0,0).
                    self.assertEqual(axis.text, "0 1 0")
                    self.assertEqual(axis.get("expressed_in"),
                                     f"front_{side}_knuckle" if end == "front" else "__model__")


if __name__ == "__main__":
    unittest.main()
