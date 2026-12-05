"""WP1: robot-model / config consistency, scene generation, seeded Tier 2 start jitter."""

import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from ir_parking.common.config import load_config
from ir_parking.wp1_simulation.generate_scene import generate, jittered_spawn
from ir_parking.wp1_simulation.robot_model import geometry_from_rear_axle


class SceneAndModelTest(unittest.TestCase):
    def test_robot_config_matches_the_gazebo_model(self):
        robot = load_config("robot")
        model = geometry_from_rear_axle()
        for name, value in model.items():
            self.assertTrue(np.allclose(robot[name], value, atol=1e-3), f"{name}: {robot[name]} vs {value}")

    def test_e1_scene_generates_with_one_lidar_and_ground_truth(self):
        with tempfile.TemporaryDirectory() as folder:
            truth = generate("e1_clear_bay", folder)
            world = ET.parse(Path(folder) / "world.sdf").getroot()
        sensors = world.findall(".//sensor")
        self.assertEqual(sorted(s.get("type") for s in sensors), ["contact", "gpu_lidar"])
        lidar = world.find(".//sensor[@type='gpu_lidar']")
        self.assertEqual(lidar.findtext("lidar/scan/horizontal/samples"), "360")
        self.assertEqual(lidar.findtext("update_rate"), "10")
        opening = truth["opening_along_m"]
        self.assertAlmostEqual(opening[1] - opening[0], 6.28, places=6)
        cars = [o for o in truth["obstacles"] if o["kind"] == "vehicle"]
        self.assertTrue(all(len(o["size"]) == 3 for o in cars))
        self.assertEqual(len([o for o in cars if o["centre"][1] < 0]), 6)


class TierTwoJitterTest(unittest.TestCase):
    def test_seeded_jitter_is_repeatable_and_bounded(self):
        along, lateral, yaw_deg = load_config("experiments")["tier2_spawn_jitter"]
        first = jittered_spawn([0.0, -3.0, 0.0], 3, (along, lateral, yaw_deg))
        self.assertEqual(first, jittered_spawn([0.0, -3.0, 0.0], 3, (along, lateral, yaw_deg)))
        self.assertLessEqual(abs(first[0]), along)
        self.assertLessEqual(abs(first[1] + 3.0), lateral)
        self.assertLessEqual(abs(math.degrees(first[2])), yaw_deg + 1e-6)

    def test_ground_truth_records_the_jittered_spawn(self):
        with tempfile.TemporaryDirectory() as folder:
            truth = generate("e1_clear_bay", folder, seed=4)
        self.assertEqual(truth["spawn_seed"], 4)
        self.assertNotEqual(truth["robot_spawn_rear_axle"], [0.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
