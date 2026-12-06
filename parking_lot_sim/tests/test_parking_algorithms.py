"""Exercise the map/plan/execute boundary without borrowing simulator poses."""

import math
from types import SimpleNamespace
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.common.geometry import inverse, Point, transform
from parking_system.common.vehicle import Footprint
from parking_system.wp2_space_assessment.assessment import (adaptive_parking_clearance, measure_opening,
                                                            observed_back_wall_heading, observed_parking_pose,
                                                            open_through, slot_score)
from parking_system.wp2_space_assessment.candidates import (candidate_poses, observed_openings,
                                                            observed_row_bays)
from parking_system.wp3_manoeuvre.recovery import observation_maneuver, retreat_path
from parking_system.wp3_manoeuvre.reverse_parking import analytical_parking, reverse_connections
from parking_system.wp3_manoeuvre.swept_path import audit_path, split_path
from parking_system.wp5_mapping.exploration import local_survey_path, survey_goals
from parking_system.wp5_mapping.occupancy import OccupancyEvidence, OccupancySnapshot, scan_rays
from parking_system.wp6_control.safety import can_stop, MovingReturns, survey_motion_limit
from parking_system.wp6_control.tracking import PathFollower, survey_speed_profile


class ParkingCoreTests(unittest.TestCase):
    footprint = Footprint(-0.55, 2.45, 1.28, 1.06)

    def test_adaptive_clearance_uses_the_least_observed_boundary(self):
        odds = np.full((120, 120), -8, dtype=np.int8)
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        bay = Point(0, 0, math.pi/2, 0)
        self.assertEqual(adaptive_parking_clearance(grid, bay, self.footprint, 0.10, 0.06, 0.9, 0.7),
                         (0.10, 1.0))
        # At a 90-degree heading one flank is in the positive world-x half.
        odds[:, 60:] = 0
        margin, coverage = adaptive_parking_clearance(grid, bay, self.footprint, 0.10, 0.06, 0.9, 0.7)
        self.assertEqual(coverage, 0.0)
        self.assertAlmostEqual(margin, 0.16)

    def test_adaptive_clearance_respects_pose_quality_and_the_configured_limit(self):
        odds = np.full((120, 120), -8, dtype=np.int8)
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        bay = Point(0, 0, 0, 0)
        for mass, match, extra, expected in ((0.7, 0.7, 0.06, 0.13), (0.9, 0.34, 0.06, 0.16),
                                              (0.1, 0.1, 0.06, 0.16), (0.1, 0.1, 0.0, 0.10)):
            with self.subTest(mass=mass, match=match, extra=extra):
                margin, coverage = adaptive_parking_clearance(grid, bay, self.footprint, 0.10, extra,
                                                               mass, match)
                self.assertEqual(coverage, 1.0)
                self.assertAlmostEqual(margin, expected)

    def test_adaptive_clearance_with_no_extra_returns_the_exact_base_margin(self):
        odds = np.zeros((120, 120), dtype=np.int8)
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        margin, coverage = adaptive_parking_clearance(grid, Point(0, 0, 0, 0), self.footprint, 0.10, 0.0, 0.0, 0.0)
        self.assertEqual((margin, coverage), (0.10, 0.0))

    def test_adaptive_clearance_changes_a_marginal_bay_decision(self):
        coordinates = (np.arange(440)-220+0.5)*0.02
        x, y = np.meshgrid(coordinates, coordinates)
        occupied = (abs(y) >= 1.34) | (x < -1.0)
        grid = OccupancySnapshot(0.02, (-220, -220), np.where(occupied, 8, -8),
                                 np.ones_like(occupied))
        bay = Point(0, 0, 0, 0)
        confident, _ = adaptive_parking_clearance(grid, bay, self.footprint, 0.10, 0.06, 0.90, 0.70)
        uncertain, _ = adaptive_parking_clearance(grid, bay, self.footprint, 0.10, 0.06, 0.60, 0.34)
        self.assertIsNotNone(observed_parking_pose(grid, bay, self.footprint, confident, []))
        self.assertIsNone(observed_parking_pose(grid, bay, self.footprint, uncertain, []))

    def test_survey_speed_profile_brakes_before_the_first_turn_sample(self):
        points = [Point(float(x), 0, 0, 0) for x in range(21)]
        points += [Point(20.5, 0.05, 0.12, 0), Point(21, 0.16, 0.24, 0)]
        profile = survey_speed_profile(points, 2.4, 0.34)
        self.assertAlmostEqual(profile[0], 2.4)
        self.assertLess(profile[18], 2.0)
        self.assertLess(profile[20], 1.2)
        self.assertAlmostEqual(profile[-1], 0.14)

    def test_live_survey_projection_uses_actual_pose_and_turn_direction(self):
        evidence = OccupancyEvidence(0.12)
        for x in range(-35, 75):
            for y in range(-40, 40):
                evidence.cells[x, y] = 8 if x == 34 and y >= 8 else -8
        grid = evidence.snapshot()
        arguments = (self.footprint, (0.0,), 2.4, 0.34, 0.30, 0.09)
        limit, conflict = survey_motion_limit(grid, Point(0, -1, 0, 0), *arguments)
        self.assertEqual((limit, conflict), (2.4, None))
        limit, conflict = survey_motion_limit(grid, Point(0, 0, 0.15, 0), *arguments)
        self.assertLess(limit, 1.2)
        self.assertIsNotNone(conflict)

    def test_recovery_can_choose_an_exit_other_than_the_previous_correction(self):
        odds = np.full((160, 160), -8, dtype=np.int8)
        grid = OccupancySnapshot(0.12, (-80, -80), odds, np.ones_like(odds, dtype=bool))
        start, previous = Point(0, 0, 0, 0), Point(2.3, 0, 0, 0)
        legs = observation_maneuver(grid, start, self.footprint, 4.75, [previous],
                                    directions=(1,), exit_margin=0.66, exclude_recent=True)
        self.assertIsNotNone(legs)
        self.assertLess(legs[0][1][-1].x, 2.0)

    def test_survey_requires_low_scan_coverage_of_candidate(self):
        odds = np.full((200, 200), -8, dtype=np.int8)
        observed = np.ones_like(odds, dtype=bool)
        ground = np.zeros_like(observed)
        ground[:, :150] = True
        grid = OccupancySnapshot(0.12, (-100, -100), odds, observed, ground)
        pose = Point(0, 0, 0, 0)
        goals = survey_goals(grid, pose, self.footprint, [], [], prefer_frontier=True)
        self.assertTrue(goals)
        self.assertTrue(all(goal.x < 6.12 for goal in goals))

    def test_observed_row_distinguishes_two_parked_flanks_from_a_wall(self):
        coordinates = (np.arange(168)-84+0.5)*0.12
        x, y = np.meshgrid(coordinates, coordinates)
        flanks = (2.9 < abs(x)) & (abs(x) < 3.6) & (3.0 < y) & (y < 6.9)
        rear = (7.6 < y) & (y < 7.86)
        grid = OccupancySnapshot(0.12, (-84, -84), np.where(flanks | rear, 8, -8),
                                 np.ones_like(flanks))
        pose = Point(0, 0, 0, 0)
        candidates = observed_row_bays(grid, pose, self.footprint, 0)
        self.assertTrue(any(abs(bay.x) < 0.3 and observed_parking_pose(grid, bay, self.footprint, 0.1, [])
                            for bay in candidates))
        wall = (2.9 < x) & (x < 3.6) & (-0.5 < y) & (y < 6.9)
        grid = OccupancySnapshot(0.12, (-84, -84), np.where(flanks | rear | wall, 8, -8),
                                 np.ones_like(flanks))
        self.assertFalse(any(abs(bay.x) < 0.3 for bay in observed_row_bays(grid, pose, self.footprint, 0)))

    def test_bay_neighbours_must_be_seen_by_the_roof_scan(self):
        coordinates = (np.arange(168)-84+0.5)*0.12
        x, y = np.meshgrid(coordinates, coordinates)
        left = (-3.6 < x) & (x < -2.9) & (3.0 < y) & (y < 6.9)
        right = (2.9 < x) & (x < 3.6) & (3.0 < y) & (y < 6.9)
        rear = (7.6 < y) & (y < 7.86)
        odds = np.where(left | right | rear, 8, -8)
        pose = Point(0, 0, 0, 0)

        base = OccupancySnapshot(0.12, (-84, -84), odds, np.ones_like(left))
        bay = next(b for b in observed_row_bays(base, pose, self.footprint, 0) if abs(b.x) < 0.3)
        target = observed_parking_pose(base, bay, self.footprint, 0.1, [])

        def scored(tall):
            grid = OccupancySnapshot(0.12, (-84, -84), odds, np.ones_like(left), tall=tall)
            return slot_score(grid, target, self.footprint, 0.1) is not None

        self.assertTrue(scored(None))
        self.assertTrue(scored(left | right | rear))
        # A flank the roof scan sees over is a low wall, not a parked car.
        self.assertFalse(scored(left | rear))

    def test_tall_layer_comes_from_the_primary_scan_only(self):
        roof, low = OccupancyEvidence(0.12), OccupancyEvidence(0.12)
        roof.insert((0.0, 0.0), [(3.0, 0.0, True), (0.0, 4.0, False)])
        low.insert((0.0, 0.0), [(0.0, 3.0, True)])
        grid = roof.snapshot((low,), ground_coverage=True)
        box = (-0.2, 0.2, 0.2)
        self.assertTrue(grid.area(Point(3.0, 0.0, 0, 0), box)[0])
        self.assertTrue(grid.area(Point(0.0, 3.0, 0, 0), box)[0])
        self.assertTrue(grid.tall_occupied(Point(3.0, 0.0, 0, 0), box))
        self.assertFalse(grid.tall_occupied(Point(0.0, 3.0, 0, 0), box))
        self.assertIsNone(roof.snapshot((low,)).tall)

    def test_high_scan_beyond_a_bay_does_not_prove_a_through_lane(self):
        odds = np.full((160, 160), -8, dtype=np.int8)
        seen = np.ones_like(odds, dtype=bool)
        ground = seen.copy()
        grid = OccupancySnapshot(0.12, (-80, -80), odds, seen, ground)
        target = Point(0, 0, 0, 0)
        self.assertTrue(open_through(grid, target, self.footprint))
        ground[:, :65] = False
        self.assertFalse(open_through(grid, target, self.footprint))

    def test_opening_measurement_keeps_an_inward_taper_for_clearance_checks(self):
        coordinates = (np.arange(168)-84+0.5)*0.12
        x, y = np.meshgrid(coordinates, coordinates)
        edge = 1.8-0.44*(y-3.0)
        flanks = (3.0 <= y) & (y <= 6.5) & (edge <= abs(x)) & (abs(x) <= edge+0.6)
        grid = OccupancySnapshot(0.12, (-84, -84), np.where(flanks, 8, -8), np.ones_like(flanks))
        openings = observed_openings(grid, Point(0, 0, 0, 0), 0)
        mouth, width = next((p, w) for p, w in openings if abs(p.x) < 0.40)
        result, evidence = measure_opening(grid, mouth, width, self.footprint, 0.10, audit=audit_path)
        self.assertGreater(width, evidence["required_width_m"])
        self.assertEqual(result, "perpendicular_footprints_blocked")
        self.assertEqual(evidence["final_samples"], evidence["final_blocked"])

    def test_unknown_space_does_not_create_a_rejection(self):
        odds = np.zeros((100, 100), dtype=np.int8)
        grid = OccupancySnapshot(0.12, (-50, -50), odds, odds != 0)
        result, evidence = measure_opening(grid, Point(0, 0, 0, 0), 3.0, self.footprint, 0.10, audit=audit_path)
        self.assertEqual(result, "insufficient_observation")
        self.assertEqual(evidence["final_blocked"], 0)

    def test_wall_alignment_recovers_the_observed_normal_at_an_arbitrary_map_heading(self):
        target = Point(4, -8, 0.74, 0)
        wall_heading = target.yaw+math.radians(3)
        frame = (target.x, target.y, wall_heading)
        wall = [transform(Point(-2.2, across, 0, 0), frame) for across in np.linspace(-2.7, 2.7, 27)]
        scan = [(p.x, p.y, True) for p in wall]
        self.assertAlmostEqual(observed_back_wall_heading(target, self.footprint, [scan]), wall_heading)
        self.assertIsNone(observed_back_wall_heading(target, self.footprint, [scan[:12]]))
        self.assertIsNone(observed_back_wall_heading(target, self.footprint, [scan[:9]+scan[18:]]))

    def test_wall_alignment_ignores_a_diagonal_obstacle_behind_the_bay(self):
        target = Point(0, 0, 0, 0)
        scan = [(-2.2+0.3*across, across, True) for across in np.linspace(-2.6, 2.6, 31)]
        self.assertIsNone(observed_back_wall_heading(target, self.footprint, [scan]))

    def test_staging_can_stop_and_shift_with_a_small_lateral_offset(self):
        approach = [Point(float(x), 0, 0, 0) for x in np.linspace(0, 1, 11)]
        reverse = list(reversed(approach))
        follower = PathFollower([(1, approach), (-1, reverse)])
        action, speed, _, _ = follower.update(Point(1, 0.18, 0, 0), 0, 0.4, 0.34, True,
                                              staging_approach=True)
        self.assertEqual((action, speed), ("shift", 0))
        self.assertEqual(follower.legs[0][0], -1)

    def test_final_reverse_alignment_prioritizes_correcting_heading(self):
        points = [Point(0, float(y), -math.pi/2, 0) for y in np.linspace(0, 2, 21)]
        pose = Point(0.25, 1.65, -1.32, 0)
        follower = PathFollower([(-1, points)])
        follower.index = 15
        action, velocity, yaw_rate, _ = follower.update(pose, -0.30, 0.40, 0.34, True,
                                                        align_final=True)
        self.assertEqual(action, "drive")
        self.assertGreaterEqual(velocity, -0.27)
        self.assertLess(yaw_rate, 0)

    def test_final_alignment_closes_the_last_straight_insertion(self):
        points = [Point(0, float(y), -math.pi/2, 0) for y in np.linspace(0, 2, 21)]
        follower = PathFollower([(-1, points)])
        follower.index = 17
        action, velocity, _, _ = follower.update(Point(0, 1.81, -math.pi/2, 0), 0.0, 0.8, 0.34, True,
                                                   align_final=True)
        self.assertEqual(action, "drive")
        self.assertGreaterEqual(velocity, -0.20)
        action, _, _, _ = follower.update(Point(0.22, 1.91, -math.pi/2, 0), 0.0, 0.8, 0.34, True,
                                           align_final=True)
        self.assertEqual(action, "settled")

    def test_final_alignment_stops_after_exceeding_the_allowed_depth(self):
        points = [Point(0, float(y), -math.pi/2, 0) for y in np.linspace(0, 2, 21)]
        follower = PathFollower([(-1, points)])
        follower.index = 18
        action, velocity, _, _ = follower.update(Point(0.20, 2.13, -math.pi/2, 0), -0.15, 0.8, 0.34, True,
                                                   align_final=True)
        self.assertEqual((action, velocity), ("deviated", 0.0))

    def test_reverse_connection_absorbs_staging_error_with_room_before_the_turn(self):
        start = Point(11.33, 15.53, 3.14, 0)
        target = Point(16.47, 22.31, -1.52, 0)
        path = next(reverse_connections(start, target, 4.75))
        self.assertEqual(path[0], start)
        self.assertAlmostEqual(path[-1].x, target.x)
        self.assertAlmostEqual(path[-1].y, target.y)
        self.assertAlmostEqual(path[-1].yaw, target.yaw)
        self.assertEqual([direction for direction, _ in split_path(path)], [-1])
        self.assertLessEqual(max(abs(point.curvature) for point in path), 1/4.75)

    def test_reverse_connection_rejects_a_lateral_correction_without_enough_depth(self):
        target = Point(0, 0, 0, 0)
        self.assertEqual(list(reverse_connections(Point(1.33, 0.49, 0.05, 0), target, 4.75)), [])
        path = next(reverse_connections(Point(2.5, 0.08, 0.02, 0), target, 4.75))
        self.assertAlmostEqual(path[-1].x, target.x)
        self.assertAlmostEqual(path[-1].y, target.y)
        self.assertEqual([direction for direction, _ in split_path(path)], [-1])

    def test_live_survey_turns_away_from_observed_obstacle_without_route(self):
        odds = np.full((140, 150), -8, dtype=np.int8)
        grid = OccupancySnapshot(0.10, (-30, -70), odds, np.ones_like(odds, dtype=bool))
        for y in np.arange(-0.2, 3.6, 0.08):
            x, j = grid.index(6.8, float(y))
            odds[j, x] = 8
        grid = OccupancySnapshot(grid.resolution, grid.origin, odds, grid.seen)
        start = Point(0, 0, 0, 0)
        path = local_survey_path(grid, start, self.footprint, 4.75, 0.1, 0j, [], [], audit=audit_path)
        self.assertIsNotNone(path)
        self.assertLess(path[-1].y, -0.5)
        self.assertTrue(all(abs(p.curvature) <= 1/4.75 for p in path))
        self.assertIsNone(audit_path(grid, [(1, path)], self.footprint, 0.1))

    def test_live_survey_waits_when_ahead_is_unobserved(self):
        odds = np.zeros((120, 120), dtype=np.int8)
        grid = OccupancySnapshot(0.1, (-40, -60), odds, np.zeros_like(odds, dtype=bool))
        self.assertIsNone(local_survey_path(grid, Point(0, 0, 0, 0), self.footprint, 4.75, 0.1, 0j, [], [],
                                            audit=audit_path))

    def test_mapping_hits_win_over_misses_in_same_scan(self):
        grid = OccupancyEvidence(1.0)
        grid.insert((0.2, 0.2), [(2.3, 0.2, True), (3.2, 0.2, False), (2.3, 0.2, True)])
        self.assertEqual(grid.cells[(2, 0)], 5)
        self.assertEqual(grid.cells[(1, 0)], -2)
        self.assertEqual(grid.cells[(3, 0)], -2)
        grid.insert((0.2, 0.2), [(3.2, 0.2, False)]*100)
        self.assertEqual(grid.cells[(2, 0)], 3)

    def test_empty_laser_ray_clears_and_invalid_rays_do_not(self):
        scan = SimpleNamespace(range_min=0.1, range_max=6.0, angle_min=0.0, angle_increment=0.2,
                               ranges=[math.inf, math.nan, 0.01, 2.0])
        rays = list(scan_rays(scan, Point(0.0, 0.0, 0.0, 0.0), 3.0))
        self.assertEqual(rays[0], (3.0, 0.0, False))
        self.assertTrue(rays[1][2])
        self.assertEqual(len(rays), 2)

    def test_footprint_can_fit_while_intermediate_sweep_hits(self):
        odds = np.full((120, 120), -8, dtype=int)
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        begin, end = Point(6.0, 0, 0, 0), Point(0.0, 0, 0, 0)
        ix, iy = grid.index(4.0, 0.8)
        odds[iy, ix] = 9
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        self.assertFalse(grid.area(end, self.footprint.bounds(0.10, parked=True))[0])
        self.assertEqual(audit_path(grid, split_path([begin, end]), self.footprint, 0.10),
                         "occupied_sweep")

    def test_gap_discovery_requires_both_neighbor_evidence_and_known_floor(self):
        grid = OccupancyEvidence(0.12)
        for x in range(-85, 85):
            for y in range(-85, 85):
                if y > 55:
                    continue
                grid.cells[x, y] = 8 if 23 < y < 50 and 13 < abs(x) < 32 else -8
        goals = candidate_poses(grid.snapshot(), Point(0, 0, 0, 0), self.footprint, [])
        self.assertTrue(goals)
        self.assertLess(abs(goals[0].x), 0.55)
        self.assertAlmostEqual(goals[0].yaw, -math.pi/2)
        self.assertLess(goals[0].y, 6.1)

    def test_bounded_aisle_does_not_count_as_a_parking_gap(self):
        cells = OccupancyEvidence(0.12)
        for x in range(-80, 80):
            for y in range(-80, 80):
                cells.cells[x, y] = 8 if 14 < abs(x) < 29 else -8
        self.assertEqual(candidate_poses(cells.snapshot(), Point(0, 0, 0, 0), self.footprint, []), [])

    def test_finite_facing_rows_do_not_turn_through_aisle_into_parking_bay(self):
        evidence = OccupancyEvidence(0.12)
        goal = Point(0, 0, 0, 0)
        for ix in range(-55, 55):
            for iy in range(-45, 45):
                x, y = (ix+0.5)*0.12, (iy+0.5)*0.12
                flank = -1.1 < x < 2.8 and 1.58 < abs(y) < 2.37
                evidence.cells[ix, iy] = 10 if flank else -10
        self.assertIsNone(slot_score(evidence.snapshot(), goal, self.footprint, 0.10))

        # A rear obstruction can hide the route on the current map, but
        # the survey history still shows that the aisle served through traffic.
        for iy in range(-12, 13):
            evidence.cells[-18, iy] = 10
        grid = evidence.snapshot()
        self.assertIsNotNone(slot_score(grid, goal, self.footprint, 0.10))
        across_aisle = [Point(x/5, 0.12, 0.02, 0) for x in range(-8, 21)]
        self.assertIsNone(slot_score(grid, goal, self.footprint, 0.10, across_aisle))
        partial = across_aisle[:12]
        self.assertIsNotNone(slot_score(grid, goal, self.footprint, 0.10, partial))

    def test_short_neighbor_ends_do_not_define_perpendicular_bay(self):
        cells = OccupancyEvidence(0.12)
        for ix in range(-60, 60):
            for iy in range(-40, 75):
                x, y = (ix+0.5)*0.12, (iy+0.5)*0.12
                occupied = 2.65 < y < 4.45 and 1.65 < abs(x) < 3.6
                cells.cells[ix, iy] = 9 if occupied else -9
        sideways = Point(0, 5.24, -math.pi/2, 0)
        self.assertIsNone(slot_score(cells.snapshot(), sideways, self.footprint, 0.10))

    def test_upper_clear_ray_cannot_erase_low_curb(self):
        upper, lower = OccupancyEvidence(0.12), OccupancyEvidence(0.12)
        upper.insert((0., 0.), [(3.0, 0., False)])
        lower.insert((0., 0.), [(2.0, 0., True)])
        point = Point(2.0, 0.0, 0.0, 0.0)
        self.assertLess(upper.snapshot().at(point), 0)
        self.assertGreater(upper.snapshot([lower]).at(point), 0)

    def test_reversing_stops_at_cusp_and_tracks_signed_command(self):
        points = [Point(x, 0, 0, 0) for x in (0, 0.5, 1.0, 0.5, 0)]
        follower = PathFollower(split_path(points))
        result = follower.update(points[2], 0.10, 0.6, 0.34, tight=True)
        self.assertEqual(result[0], "stopping")
        self.assertEqual(follower.update(points[2], 0, 0.6, 0.34, tight=True)[0], "shift")
        action, speed, _, direction = follower.update(points[2], 0, 0.4, 0.34, tight=True)
        self.assertEqual((action, direction), ("drive", -1))
        self.assertLess(speed, 0)
        action, *_ = follower.update(points[-1], 0, 0.4, 0.34, tight=True)
        self.assertEqual(action, "settled")

    def test_inspection_can_settle_after_a_turn_without_relaxing_parking_stop(self):
        points = [Point(x, 0, 0, 0) for x in (0, 0.15, 0.30, 0.45)]
        approach = Point(0.42, 0.10, 0.37, 0)
        follower = PathFollower([(1, points)])
        self.assertEqual(follower.update(approach, 0.1, 0.85, 0.34, tight=False,
                                         inspection_approach=True)[0], "stopping")
        self.assertEqual(follower.update(approach, 0, 0.85, 0.34, tight=False,
                                         inspection_approach=True)[0], "settled")
        parking = PathFollower([(1, points)])
        self.assertEqual(parking.update(approach, 0, 0.4, 0.34, tight=True)[0], "deviated")

    def test_stop_check_considers_speed_shift_and_rear_hazard(self):
        front = np.array([[4.2, 0.2]])
        self.assertTrue(can_stop(front, self.footprint, 0.5, (0.,), 0.34, 0.30, 0.09))
        self.assertFalse(can_stop(front, self.footprint, 1.45, (0.,), 0.34, 0.30, 0.09))
        rear = np.array([[-1.02, 0.2]])
        self.assertFalse(can_stop(rear, self.footprint, -0.4, (0.,), 0.34, 0.30, 0.09))

    def test_crossing_return_can_stop_command_before_entering_lane(self):
        tracker = MovingReturns()
        for time, lateral in ((0.0, 3.1), (0.2, 2.86), (0.4, 2.62), (0.6, 2.38)):
            tracker.update(np.array([[3.9, lateral-0.1], [4.0, lateral], [4.1, lateral+0.1]]), time)
        active = tracker.active(0.6)
        self.assertEqual(active.shape, (1, 2, 2))
        self.assertLess(active[0, 1, 1], -0.8)
        self.assertFalse(can_stop(np.empty((0, 2)), self.footprint, 1.0, (0.,),
                                  0.34, 0.30, 0.09, moving=active))
        self.assertIsNone(tracker.active(1.1))

    def test_recovery_retraces_body_headings_in_reverse(self):
        trace = [Point(i*0.2, 0, 0, 0) for i in range(12)]
        legs = retreat_path(trace, Point(2.4, 0, 0, 0))
        self.assertEqual(legs[0][0], -1)
        self.assertEqual(legs[0][1][-1].x, 0)

    def test_recovery_requires_observed_sweep_and_prefers_withdrawal(self):
        pose = Point(0, 0, 0, 0)
        odds = np.full((120, 120), -8, dtype=int)
        grid = OccupancySnapshot(0.12, (-60, -60), odds, np.ones_like(odds, dtype=bool))
        legs = observation_maneuver(grid, pose, self.footprint, 4.75, [])
        self.assertEqual(legs[0][0], -1)
        unknown = np.zeros_like(odds)
        grid = OccupancySnapshot(0.12, (-60, -60), unknown, np.zeros_like(odds, dtype=bool))
        self.assertIsNone(observation_maneuver(grid, pose, self.footprint, 4.75, []))

    def test_analytic_candidate_ends_in_observed_bay_with_reverse_motion(self):
        evidence = OccupancyEvidence(0.12)
        for ix in range(-100, 80):
            for iy in range(-70, 85):
                x, y = (ix+0.5)*0.12, (iy+0.5)*0.12
                occupied = (2.7 < y < 6.8 and (-10.0 < x < -8.0 or -1.5 < x < 0.4)
                            or 7.05 < y < 7.25)
                evidence.cells[ix, iy] = 10 if occupied else -10
        plans = analytical_parking(evidence.snapshot(), Point(0, 0, 0, 0),
                                    0.0, self.footprint, [], 4.75, 0.10, score_bay=slot_score)
        valid = [(goal, legs) for goal, legs, reason in plans if not reason]
        self.assertTrue(valid)
        goal, legs = valid[0]
        self.assertAlmostEqual(goal.yaw, -math.pi/2)
        self.assertEqual(legs[0][0], -1)

    def test_odom_alignment_round_trip(self):
        origin = (-17.0, 22.0, 1.14)
        point = Point(11.0, 5.0, -1.0, 0.0)
        back = transform(transform(point, origin), inverse(origin))
        self.assertAlmostEqual(back.x, point.x)
        self.assertAlmostEqual(back.y, point.y)
        self.assertAlmostEqual(back.yaw, point.yaw)


if __name__ == "__main__":
    unittest.main()
