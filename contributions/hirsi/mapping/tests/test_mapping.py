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
import detect_on_map
import generate_case_worlds
import lidar_sim
import synthetic_lot

DEFAULT = json.loads((ROOT/"config/mapping.json").read_text())


def small_mapper(**changes):
    """10 m x 10 m grid, lidars at the rear axle, so cells are easy to predict."""
    cfg = dict(DEFAULT, origin=[0.0, 0.0, 0.0], size_m=[10.0, 10.0], no_return_free_m=3.0,
               lidars={"lidar_link": [0.0, 0.0, 0.0], "low_front_link": [0.0, 0.0, 0.0]},
               layers={"main": ["lidar_link"], "low": ["low_front_link"]})
    cfg.update(changes)
    return LogOddsMapper(cfg)


POSE = (1.025, 5.025, 0.0)   # centre of cell (i=20, j=100)


def beam(mapper, r, pose=POSE, range_max=60.0, frame="lidar_link"):
    mapper.integrate(pose, frame, [r], 0.0, 0.0, 0.12, range_max)


def seen(mapper):
    return (mapper.hits + mapper.misses)[0] > 0


class Mapping(unittest.TestCase):
    def test_one_ray_frees_cells_and_marks_endpoint(self):
        m = small_mapper()
        beam(m, 3.0)                          # ends at x = 4.025 -> cell i = 80
        row = m.log_odds[0, 100]
        self.assertTrue(np.all(row[20:80] < 0))
        self.assertGreater(row[80], 0)
        self.assertEqual(m.hits[0, 100, 80], 1)
        self.assertTrue(np.all(m.misses[0, 100, 20:80] == 1))
        self.assertFalse(seen(m)[100, 81:].any())

    def test_no_return_gives_free_space_but_no_endpoint(self):
        for r in (math.inf, 60.0, 75.0):
            m = small_mapper()
            beam(m, r)
            self.assertEqual(m.hits.sum(), 0)
            self.assertTrue(np.all(m.log_odds[0, 100, 20:80] < 0))
            self.assertFalse(seen(m)[100, 81:].any())

    def test_invalid_readings_change_nothing(self):
        for r in (math.nan, 0.05, -math.inf):
            m = small_mapper()
            beam(m, r)
            self.assertFalse(seen(m).any())

    def test_repeated_hits_saturate_at_the_clamp(self):
        m = small_mapper()
        for _ in range(100):
            beam(m, 3.0)
        self.assertEqual(m.log_odds[0, 100, 80], DEFAULT["l_max"])
        self.assertTrue(np.all(m.log_odds[0, 100, 20:80] == DEFAULT["l_min"]))
        self.assertEqual(m.hits[0, 100, 80], 100)
        self.assertEqual(m.occupancy()[100, 80], round(100*(1 - 1/(1 + math.exp(DEFAULT["l_max"])))))

    def test_unknown_stays_unknown(self):
        m = small_mapper()
        self.assertTrue(np.all(m.occupancy() == -1))
        beam(m, 3.0)
        data = m.occupancy()
        self.assertEqual((data >= 0).sum(), 61)                       # 60 free + 1 endpoint
        self.assertTrue(np.all(data[:100] == -1) and np.all(data[101:] == -1))

    def test_sensor_pose_includes_the_lidar_mount(self):
        m = small_mapper(lidars={"lidar_link": [1.0, 0.0, 0.0]}, layers={"main": ["lidar_link"]})
        beam(m, 2.0, pose=(5.025, 2.025, math.pi/2))  # lidar at (5.025, 3.025), beam points +y
        self.assertEqual(m.hits[0, 100, 100], 1)
        self.assertEqual(m.misses[0, 40, 100], 0)
        self.assertEqual(m.misses[0, 61, 100], 1)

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

    def test_low_layer_hit_survives_main_lidar_passing_over(self):
        m = small_mapper()
        for _ in range(10):
            beam(m, 3.0, frame="low_front_link")
            beam(m, 5.0)                                              # main beam passes over cell 80
        self.assertGreaterEqual(m.occupancy()[100, 80], OCCUPIED)
        self.assertLessEqual(m.occupancy()[100, 50], FREE)

    def test_unknown_to_the_low_layer_is_not_free_within_its_reach(self):
        m = small_mapper()
        for _ in range(3):
            beam(m, 5.0)                                              # main frees row 100 up to x = 6
        m.integrate(POSE, "low_front_link", [math.inf], math.pi/2, 0.0, 0.05, 2.0)   # low looks +y, reach 2 m
        row = m.occupancy()[100]
        self.assertTrue(np.all(row[21:60] == -1))                     # in low reach, never seen low
        self.assertTrue(np.all(row[61:119] <= FREE))                  # beyond low reach: main decides

    def test_scan_matching_recovers_a_pose_error(self):
        s = dict(lidar_sim.sensor("lidar_link"), noise_std=0.0)
        m = small_mapper(size_m=[20.0, 20.0], layers={"main": ["lidar_link"]}, lidars={"lidar_link": [0.0, 0.0, 0.0]})
        walls = np.array([[10, 18, 0, 16, 0.3], [2, 10, 0, 0.3, 14], [15, 6, 0.4, 3, 2]])
        true = (8.0, 9.0, 0.2)
        args = ("lidar_link", lidar_sim.scan(true, walls, s), s["angle_min"], s["angle_increment"], s["range_min"], s["range_max"])
        m.integrate(true, *args)
        best = m.match((8.1, 8.95, 0.2 + math.radians(1.0)), *args)
        self.assertLess(math.dist(best[:2], true[:2]), 0.03)
        self.assertLess(abs(best[2] - true[2]), math.radians(0.3))

    def test_config_mounts_match_urdf(self):
        for frame, mount in DEFAULT["lidars"].items():
            self.assertTrue(np.allclose(mount, lidar_sim.mount(frame)[0]), frame)

    def test_simulated_beam_hits_a_box_face(self):
        s = dict(lidar_sim.sensor("lidar_link"), noise_std=0.0)
        ranges = lidar_sim.scan((0.0, 0.0, 0.0), np.array([[5.0, 0.0, 0.0, 2.0, 2.0]]), s)
        forward = np.argmin(np.abs(s["angle_min"] + np.arange(s["samples"])*s["angle_increment"]))
        self.assertAlmostEqual(ranges[forward], 4.0, places=2)
        self.assertTrue(np.isposinf(ranges[0]))

    def test_mapper_uses_no_test_or_ground_truth_data(self):
        for path in (Path(log_odds.__file__), ROOT/"scripts/mapping_node.py"):
            source = path.read_text()
            for banned in ("tests", "synthetic_lot", "lot_map", "ground_truth", "evaluation_pose"):
                self.assertNotIn(banned, source, path.name)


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

    def test_low_lidars_map_the_s3_aisle_obstacle(self):
        out, lot = generate_case_worlds.OUT, synthetic_lot.ROOT
        with tempfile.TemporaryDirectory() as tmp:
            generate_case_worlds.OUT = Path(tmp)
            try:
                truth, case = detect_on_map.load_case("s3")
                o = truth["obstacles"][0]
                start = detect_on_map.lane(truth, case)
                face = o["centre_m"][1] + o["size_m"][1]/2 + 0.02
                xs = np.arange(o["centre_m"][0] - 4.0, o["centre_m"][0] - 1.0, 0.05)
                points = np.column_stack((xs, np.full_like(xs, face)))
                drive = np.arange(0.0, 8.0, 0.1)
                main, _ = detect_on_map.build_map(start, detect_on_map.MAIN, drive)
                both, _ = detect_on_map.build_map(start, detect_on_map.ALL, drive)
                self.assertEqual(main.classify(points)[0].mean(), 0.0)
                self.assertGreater(both.classify(points)[0].mean(), 0.5)
            finally:
                generate_case_worlds.OUT, synthetic_lot.ROOT = out, lot


if __name__ == "__main__":
    unittest.main()
