import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests"), str(ROOT/"scripts")]
from parking_system.common.obstacle_map import FREE, OCCUPIED
from parking_system.wp5_mapping import log_odds
from parking_system.wp5_mapping.log_odds import LogOddsMapper, updates_to_reach
import generate_case_worlds
import lidar_sim

DEFAULT = json.loads((ROOT/"config/mapping.json").read_text())


def small_mapper(**changes):
    """10 m x 10 m grid, lidar at the rear axle, so cells are easy to predict."""
    cfg = dict(DEFAULT, origin=[0.0, 0.0, 0.0], size_m=[10.0, 10.0], lidar_mount=[0.0, 0.0, 0.0],
               no_return_free_m=3.0)
    cfg.update(changes)
    return LogOddsMapper(cfg)


POSE = (1.025, 5.025, 0.0)   # centre of cell (i=20, j=100)


def beam(mapper, r, pose=POSE, range_max=60.0):
    mapper.integrate(pose, [r], 0.0, 0.0, 0.12, range_max)


class Mapping(unittest.TestCase):
    def test_one_ray_frees_cells_and_marks_endpoint(self):
        m = small_mapper()
        beam(m, 3.0)                          # ends at x = 4.025 -> cell i = 80
        row = m.log_odds[100]
        self.assertTrue(np.all(row[20:80] < 0))
        self.assertGreater(row[80], 0)
        self.assertEqual(m.hits[100, 80], 1)
        self.assertTrue(np.all(m.misses[100, 20:80] == 1))
        self.assertFalse(m.observed[100, 81:].any())

    def test_no_return_gives_free_space_but_no_endpoint(self):
        for r in (math.inf, 60.0, 75.0):
            m = small_mapper()
            beam(m, r)
            self.assertEqual(m.hits.sum(), 0)
            self.assertTrue(np.all(m.log_odds[100, 20:80] < 0))
            self.assertFalse(m.observed[100, 81:].any())

    def test_invalid_readings_change_nothing(self):
        for r in (math.nan, 0.05, -math.inf):
            m = small_mapper()
            beam(m, r)
            self.assertFalse(m.observed.any())

    def test_repeated_hits_saturate_at_the_clamp(self):
        m = small_mapper()
        for _ in range(100):
            beam(m, 3.0)
        self.assertEqual(m.log_odds[100, 80], DEFAULT["l_max"])
        self.assertTrue(np.all(m.log_odds[100, 20:80] == DEFAULT["l_min"]))
        self.assertEqual(m.hits[100, 80], 100)
        self.assertEqual(m.occupancy()[100, 80], round(100*(1 - 1/(1 + math.exp(DEFAULT["l_max"])))))

    def test_unknown_stays_unknown(self):
        m = small_mapper()
        self.assertTrue(np.all(m.occupancy() == -1))
        beam(m, 3.0)
        data = m.occupancy()
        self.assertEqual((data >= 0).sum(), 61)                       # 60 free + 1 endpoint
        self.assertTrue(np.all(data[:100] == -1) and np.all(data[101:] == -1))

    def test_sensor_pose_includes_the_lidar_mount(self):
        m = small_mapper(lidar_mount=[1.0, 0.0, 0.0])
        beam(m, 2.0, pose=(5.025, 2.025, math.pi/2))  # lidar at (5.025, 3.025), beam points +y
        self.assertEqual(m.hits[100, 100], 1)
        self.assertEqual(m.misses[40, 100], 0)
        self.assertEqual(m.misses[61, 100], 1)

    def test_export_matches_obstacle_map_conventions(self):
        m = small_mapper(origin=[-2.0, 3.0, 0.0])
        pose = (-0.975, 5.025, 0.0)
        for _ in range(3):
            beam(m, 3.0, pose=pose)
        grid = m.to_obstacle_map()
        self.assertEqual(grid.data.shape, (200, 200))
        self.assertEqual(grid.data.dtype, np.int16)
        self.assertEqual(grid.resolution, 0.05)
        self.assertTrue(np.allclose(grid.origin, (-2.0, 3.0, 0.0)))
        values = grid.data[grid.data >= 0]
        self.assertTrue(np.all(values <= 100))
        occupied, free = grid.classify([(2.03, 5.03), (0.5, 5.03), (0.5, 8.0)])
        self.assertEqual(occupied.tolist(), [True, False, False])
        self.assertEqual(free.tolist(), [False, True, False])

    def test_sensor_model_fits_jens_thresholds(self):
        self.assertEqual(updates_to_reach(OCCUPIED, DEFAULT["l_occ"], DEFAULT), 1)
        self.assertEqual(updates_to_reach(FREE, DEFAULT["l_free"], DEFAULT), 3)

    def test_config_mount_matches_urdf(self):
        mount, _ = lidar_sim.mount()
        self.assertTrue(np.allclose(DEFAULT["lidar_mount"], mount))

    def test_simulated_beam_hits_a_box_face(self):
        s = dict(lidar_sim.sensor(), noise_std=0.0)
        ranges = lidar_sim.scan((0.0, 0.0, 0.0), np.array([[5.0, 0.0, 0.0, 2.0, 2.0]]), s)
        forward = np.argmin(np.abs(s["angle_min"] + np.arange(s["samples"])*s["angle_increment"]))
        self.assertAlmostEqual(ranges[forward], 4.0, places=2)
        self.assertTrue(np.isposinf(ranges[0]))

    def test_mapper_uses_no_test_or_ground_truth_data(self):
        source = Path(log_odds.__file__).read_text()
        for banned in ("tests", "synthetic_lot", "lot_map", "ground_truth", "evaluation_pose"):
            self.assertNotIn(banned, source)


class CaseWorlds(unittest.TestCase):
    def test_each_world_holds_only_its_case(self):
        lot = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
        spawns = {c["id"]: c["spawn_rear_axle"] for c in lot["scenarios"]}
        out = generate_case_worlds.OUT
        with tempfile.TemporaryDirectory() as tmp:
            generate_case_worlds.OUT = Path(tmp)
            try:
                for case in spawns:
                    root = generate_case_worlds.build(case)
                    truth = json.loads((root/"config/scene_ground_truth.json").read_text())
                    self.assertEqual([c["id"] for c in truth["scenarios"]], [case])
                    self.assertTrue(all(o["case"] == case for o in truth["obstacles"]))
                    self.assertEqual(truth["scenarios"][0]["spawn_rear_axle"], spawns[case])
                    self.assertTrue((root/"worlds/parking_lot.sdf").is_file())
            finally:
                generate_case_worlds.OUT = out


if __name__ == "__main__":
    unittest.main()
