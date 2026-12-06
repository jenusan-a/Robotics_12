"""Offline unit tests for WP5 WorldModel (scan fusion, SLAM merge, alignment, survey goals)."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.common.geometry import Point
from parking_system.common.vehicle import Footprint
from parking_system.wp5_mapping.world_model import WorldModel

TOPICS = ("/scan", "/scan_low_front", "/scan_low_rear")


def fake_scan(ranges, rmax=18.0):
    return SimpleNamespace(
        ranges=ranges,
        range_min=0.1,
        range_max=rmax,
        angle_min=-math.pi / 2,
        angle_increment=math.pi / max(1, len(ranges) - 1),
    )


class WorldModelTests(unittest.TestCase):
    def setUp(self):
        self.world = WorldModel(0.20, TOPICS, localization_offset=[0.1, -0.1, 0.0])
        self.footprint = Footprint(-0.55, 2.45, 1.28, 1.06)

    def test_scan_insertion_snapshot_cache_and_slam_merge(self):
        pose = Point(0.0, 0.0, 0.0, 0.0)
        ok = self.world.insert_scan("/scan", 1.0, fake_scan([4.0]*20), pose,
                                    exploration=True, axis_voter=lambda _rays: 1.0+0j)
        self.assertTrue(ok)
        self.world.insert_scan("/scan_low_front", 1.0, fake_scan([5.0]*10, rmax=6.0), pose,
                               exploration=True, axis_voter=lambda _rays: 0j)
        self.world.insert_scan("/scan_low_rear", 1.0, fake_scan([5.0]*10, rmax=6.0), pose,
                               exploration=True, axis_voter=lambda _rays: 0j)
        self.assertTrue(self.world.has_fresh_scans(1.2))
        self.assertGreater(self.world.axis_vote.real, 0.9)

        # Record SLAM map with occupied cells outside direct lidar hits and verify merge + cache
        slam = np.zeros((40, 40), dtype=np.int8)
        slam[20, 30] = 100
        self.world.record_slam_map(slam.ravel().tolist(), 40, 40, 0.20, (-4.0, -4.0, 0.0), 1.0)
        self.world.slam_alignment = (0.0, 0.0, 0.0)
        g1 = self.world.snapshot(exploration=True)
        g2 = self.world.snapshot(exploration=True)
        self.assertIs(g1, g2)
        costs = WorldModel.planning_costs(g1)
        self.assertEqual(len(costs), g1.width * g1.height)
        self.assertIn(100, costs)

    def test_map_frame_grid_reads_the_slam_map_without_odom_alignment(self):
        pose = Point(0.0, 0.0, 0.0, 0.0)
        for topic, rmax in zip(TOPICS, (18.0, 6.0, 6.0)):
            self.world.insert_scan(topic, 1.0, fake_scan([4.0]*40, rmax=rmax), pose,
                                   exploration=True, axis_voter=lambda _rays: 0j)
        slam = np.zeros((40, 40), dtype=np.int8)
        slam[38, 30] = 100       # map point (2.1, 3.7): outside the 4 m scan arc, inside the grid
        self.world.record_slam_map(slam.ravel().tolist(), 40, 40, 0.20, (-4.0, -4.0, 0.0), 1.0)
        # A large odom drift must not move SLAM evidence once the grid is in the map frame.
        self.world.slam_alignment = (1.0, 0.0, 0.0)
        self.world.grid_in_map_frame = True
        grid = self.world.snapshot(exploration=True)
        x, y = grid.index(2.1, 3.7)
        self.assertTrue(grid.occupied[y, x])
        x, y = grid.index(1.1, 3.7)
        self.assertFalse(grid.occupied[y, x])

    def test_survey_trace_spacing_and_model_refresh_gate(self):
        p0 = Point(0.0, 0.0, 0.0, 0.0)
        self.world.record_survey_pose(p0)
        self.world.record_survey_pose(Point(0.10, 0.0, 0.0, 0.0))
        self.world.record_survey_pose(Point(0.25, 0.0, 0.0, 0.0))
        self.assertEqual(len(self.world.survey_trace), 2)
        self.assertFalse(self.world.should_refresh_model(Point(3.0, 0.0, 0.0, 0.0), 5.0, busy=False))
        self.assertTrue(self.world.should_refresh_model(Point(6.5, 0.0, 0.0, 0.0), 5.0, busy=False))
        self.assertFalse(self.world.should_refresh_model(Point(7.0, 0.0, 0.0, 0.0), 9.0, busy=False))

    def test_alignment_transitions_with_particle_streak(self):
        pose = Point(1.0, 0.0, 0.0, 0.0)
        self.world.localization = SimpleNamespace(alignment=(0.05, -0.04, 0.01))
        self.world.localized_at = 10.0
        self.world.localization_streak = 2
        ready, events = self.world.update_alignment(pose, 10.2, (0.0, 0.0, 0.0))
        self.assertFalse(ready)
        self.assertEqual(events, [])

        self.world.localization_streak = 3
        ready, events = self.world.update_alignment(pose, 10.2, (0.0, 0.0, 0.0))
        self.assertTrue(ready)
        self.assertEqual(events[0][0], "particle_pose_enabled_for_navigation")

        ready, events = self.world.update_alignment(pose, 12.5, (0.0, 0.0, 0.0))
        self.assertFalse(ready)
        self.assertEqual(events[0][0], "particle_pose_unavailable")

    def test_survey_blockages_expire_by_conflict_and_transient_ttl(self):
        g_conflict = Point(5.0, 0.0, 0.0, 0.0)
        g_transient = Point(8.0, 0.0, 0.0, 0.0)
        conflict_pt = Point(3.0, 0.0, 0.0, 0.0)
        blockages = [
            (g_conflict, conflict_pt, 10.0),
            (g_transient, None, 10.0),
        ]
        # At t=20s (< 15s since 10s), both remain active
        active_20 = WorldModel.active_survey_blockages(blockages, 20.0)
        self.assertEqual([e[0] for e in active_20], [g_conflict, g_transient])
        # At t=26s (> 15s transient TTL, < 35s conflict TTL), only conflict remains
        active_26 = WorldModel.active_survey_blockages(blockages, 26.0)
        self.assertEqual([e[0] for e in active_26], [g_conflict])
        # At t=46s (> 35s conflict TTL), both have expired
        self.assertEqual(WorldModel.active_survey_blockages(blockages, 46.0), [])


if __name__ == "__main__":
    unittest.main()
