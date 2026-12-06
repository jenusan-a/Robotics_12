"""Offline checks of the generated gap-width boundary cases (no ROS or Gazebo)."""

import json
import math
from pathlib import Path
import re
import shutil
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.wp1_simulation import boundary_cases as boundary
from parking_system.wp1_simulation import scene_scenarios as suite
from parking_system.wp1_simulation.scene_geometry import overlaps, rectangle
from parking_system.wp4_evaluation.evaluate_run import reference_cases, scenario_check

CHANGED = {"car_S3_-1", "car_S3_1", "parking_robot"}
NOMINAL = {"GW-2": 2.08, "GW-1": 2.20, "GW+1": 2.44, "GW+2": 2.56, "GE-1": 3.28, "GE+1": 3.52}
# Labels follow the independent reference (footprint threshold), not the method under test.
EXPECTED = {"GW-2": "REJECT", "GW-1": "REJECT", "GW+1": "ACCEPT", "GW+2": "ACCEPT", "GE-1": "ACCEPT", "GE+1": "ACCEPT"}
BELOW, ABOVE = "feasible_below_entry_search_limit", "feasible_above_entry_search_limit"
REGION = {"GW-2": "infeasible", "GW-1": "infeasible", "GW+1": BELOW, "GW+2": BELOW, "GE-1": BELOW, "GE+1": ABOVE}


def load(path):
    return json.loads((ROOT/path).read_text())


def strip(element):
    for node in element.iter():
        if node.text is not None and not node.text.strip():
            node.text = None
        node.tail = None
    return element


class BoundaryCaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.truth = load("config/scene_ground_truth.json")
        cls.manifest = load("config/parking_scenarios.json")
        cls.robot = load("config/limo.json")
        cls.parking = load("config/parking.json")
        cls.cases = {case["id"]: case for case in cls.truth["scenarios"] if case["id"] in NOMINAL}
        cls.worlds = {key: ET.parse(ROOT/boundary.world_name(key)).getroot().find("world") for key in NOMINAL}
        cls.s3 = ET.parse(ROOT/"worlds/case_s3.sdf").getroot().find("world")

    def test_threshold_from_configs(self):
        self.assertAlmostEqual(self.robot["footprint_size_m"][1], 2.12)
        self.assertAlmostEqual(self.parking["parking_clearance_m"], 0.10)
        self.assertAlmostEqual(self.parking["grid_resolution_m"], 0.12)
        self.assertAlmostEqual(boundary.required_width(self.robot, self.parking), 2.32)

    def test_committed_files_match_generator_in_temp_dir(self):
        outputs = boundary.build(ROOT)
        self.assertEqual(set(outputs), {*map(boundary.world_name, NOMINAL), *boundary.SCENARIO_FILES})
        with tempfile.TemporaryDirectory() as directory:
            boundary.write(outputs, directory)
            for path in outputs:
                self.assertEqual((Path(directory)/path).read_bytes(), (ROOT/path).read_bytes(), path)
            # Idempotent: generating again from the generated tree changes nothing.
            for path in ("config/limo.json", "config/parking.json", "worlds/case_s3.sdf"):
                shutil.copy(ROOT/path, Path(directory)/path)
            self.assertEqual(boundary.build(directory), outputs)

    def test_entries_identical_in_both_configs_and_after_base_cases(self):
        self.assertEqual(self.manifest["cases"], self.truth["scenarios"])
        self.assertEqual([case["id"] for case in self.truth["scenarios"]],
                         [f"S{i}" for i in range(1, 7)] + list(NOMINAL))

    def test_labels_zones_and_goal(self):
        s3 = next(case for case in self.truth["scenarios"] if case["id"] == "S3")
        for key, case in self.cases.items():
            with self.subTest(key):
                width = NOMINAL[key]
                self.assertEqual(case["expected"], EXPECTED[key])
                self.assertAlmostEqual(case["opening_width_m"], width)
                self.assertAlmostEqual(case["width_margin_m"], width-2.32)
                self.assertEqual(case["variant_of"], "S3")
                self.assertEqual(case["threshold_region"], REGION[key])
                self.assertAlmostEqual(case["entry_search_margin_m"], width-3.40)
                self.assertEqual(case["expected"], "ACCEPT" if width >= 2.32 else "REJECT")
                self.assertEqual(case["goal_pose_m_deg"], s3["goal_pose_m_deg"])
                x = s3["goal_pose_m_deg"][0]
                zone = case["target_zone_xyxy_m"]
                self.assertAlmostEqual(zone[0], x-width/2)
                self.assertAlmostEqual(zone[2], x+width/2)
                self.assertEqual([zone[1], zone[3]], [s3["target_zone_xyxy_m"][1], s3["target_zone_xyxy_m"][3]])
                # Sedan-sized padded check: fits once past the footprint threshold.
                self.assertEqual(case["static_goal_fits"], REGION[key] != "infeasible")
        # Entry limit sits on the same 0.12 m grid, 9 cells above 2.32 m.
        self.assertAlmostEqual((boundary.ENTRY_SEARCH_LIMIT_M-2.32)/0.12, 9.0)
        low, high = boundary.ENTRY_SEARCH_SWEEP_M["alignment_band"]
        self.assertLess(NOMINAL["GE-1"], low)
        self.assertGreater(NOMINAL["GE+1"], high)

    def test_measured_opening_equals_nominal(self):
        cars = {bay["car"]["model_name"]: bay["car"] for bay in self.truth["bays"] if bay["occupied"]}
        for key, world in self.worlds.items():
            with self.subTest(key):
                placed = []
                for name in boundary.NEIGHBOURS:
                    pose = [float(v) for v in world.find(f"model[@name='{name}']").findtext("pose").split()]
                    placed.append(dict(cars[name], position_m=pose[:3], yaw_rad=pose[5]))
                width = boundary.measured_opening(placed)
                self.assertLess(abs(width-NOMINAL[key]), 1e-3)
                # Symmetric about the S3 bay centre.
                self.assertAlmostEqual((placed[0]["position_m"][0]+placed[1]["position_m"][0])/2, -14.0, places=6)
                # No other obstacle reaches into the opening over the bay depth.
                band = rectangle((-14.0, -14.6), NOMINAL[key]-2e-3, 4.62, 0.0)
                obstacles = suite.obstacle_polygons(suite.case_bays(self.truth["bays"], self.cases[key]))
                self.assertEqual([name for name, polygon in obstacles if overlaps(band, polygon)], [])

    def test_only_neighbours_and_robot_differ_from_s3(self):
        def models(world):
            return {model.get("name"): model for model in world}
        base = models(self.s3)
        for key, world in self.worlds.items():
            with self.subTest(key):
                variant = models(world)
                self.assertEqual(list(variant), list(base))
                for name, element in base.items():
                    first, second = strip(ET.fromstring(ET.tostring(element))), strip(ET.fromstring(ET.tostring(variant[name])))
                    if name in CHANGED:
                        first.find("pose").text = second.find("pose").text = None
                    self.assertEqual(ET.tostring(first), ET.tostring(second), name)
                # Byte level: exactly three <pose> lines change.
                s3_lines = (ROOT/"worlds/case_s3.sdf").read_text().splitlines()
                case_lines = (ROOT/boundary.world_name(key)).read_text().splitlines()
                self.assertEqual(len(s3_lines), len(case_lines))
                changed = [(a, b) for a, b in zip(s3_lines, case_lines) if a != b]
                self.assertEqual(len(changed), 3)
                self.assertTrue(all(re.fullmatch(r"\s*<pose>[^<]*</pose>", b) for _, b in changed))

    def test_start_west_of_bay_collision_free_and_recorded(self):
        offset = self.robot["wheelbase_m"]/2
        for key, case in self.cases.items():
            with self.subTest(key):
                pose = [float(v) for v in self.worlds[key].find("model[@name='parking_robot']").findtext("pose").split()]
                spawn = case["spawn_pose_m_deg"]
                self.assertEqual(spawn, [-17.0674, -10.475, 0.0])
                self.assertLess(math.hypot(pose[0]-spawn[0], pose[1]-spawn[1]), 1e-6)
                self.assertAlmostEqual(math.degrees(pose[5]), spawn[2])
                # Rear axle about 4 m west of the bay centre, facing it.
                self.assertAlmostEqual(spawn[0]-offset, -18.0, places=3)
                self.assertLess(spawn[0]-offset, case["target_zone_xyxy_m"][0])
                obstacles = suite.obstacle_polygons(suite.case_bays(self.truth["bays"], case))
                # LIMO body with the steered-wheel width and 0.12 m on each side.
                body = boundary.start_footprint(self.robot, spawn)
                centre = [sum(point[i] for point in body)/4 for i in (0, 1)]
                padded = rectangle(centre, self.robot["footprint_size_m"][0]+0.24,
                                   self.robot["steered_envelope_width_m"]+0.24, math.radians(spawn[2]))
                self.assertEqual([name for name, polygon in obstacles if overlaps(padded, polygon)], [])
                self.assertTrue(all(-24 < x < 24 and -17.395 < y < -0.6 for x, y in body))
                # The sedan-sized padded start check.
                self.assertEqual(suite.pose_collisions(spawn, obstacles), [])

    def test_only_known_envelope_overlap(self):
        """Moving the neighbours apart closes S3's gaps to the next cars out.

        car_S3_-1 overlaps car_south_filler_1 (all cases) and car_S3_1 overlaps
        car_south_filler_2 (GE cases) on the far side from the bay; see
        docs/BOUNDARY_CASES.md. No other pair may overlap.
        """
        for key, case in self.cases.items():
            with self.subTest(key):
                cars = [(bay["car"]["model_name"], rectangle(bay["car"]["position_m"], *bay["car"]["envelope_m"][:2],
                                                             bay["car"]["yaw_rad"]))
                        for bay in suite.case_bays(self.truth["bays"], case)]
                pairs = {(a, b) for i, (a, p) in enumerate(cars) for b, q in cars[i+1:] if overlaps(p, q)}
                allowed = {("car_S3_-1", "car_south_filler_1"), ("car_S3_1", "car_south_filler_2")}
                self.assertLessEqual({tuple(sorted(pair, key=lambda n: not n.startswith("car_S3"))) for pair in pairs},
                                     allowed)

    def test_launch_and_run_script_accept_the_ids(self):
        ids = list(NOMINAL)
        self.assertEqual(boundary.case_ids(), ids)
        for launch in ("launch/autonomous_parking.launch.py", "launch/parking_lot.launch.py"):
            text = (ROOT/launch).read_text()
            for key in ids:
                self.assertIn(f'"{key}"', text, launch)
        pattern = re.search(r'=~ \^(.*)\$ \]\]', (ROOT/"run.sh").read_text()).group(1)
        for key in ids + [f"S{i}" for i in range(1, 7)]:
            self.assertRegex(key, f"^{pattern}$")
            self.assertTrue((ROOT/f"worlds/case_{key.lower()}.sdf").is_file())

    def test_case_bays_and_evaluator_zone_selection(self):
        case = self.cases["GW+2"]
        moved = {bay["car"]["model_name"]: bay["car"]["position_m"] for bay in suite.case_bays(self.truth["bays"], case)}
        self.assertEqual(moved["car_S3_-1"], [-16.34, -14.6, 0.0])
        shared = {bay["car"]["model_name"]: bay["car"]["position_m"] for bay in self.truth["bays"] if bay["occupied"]}
        self.assertEqual(shared["car_S3_-1"], [-15.91, -14.6, 0.0])  # survey left untouched
        self.assertEqual([c["id"] for c in reference_cases(self.truth)], [f"S{i}" for i in range(1, 7)])
        self.assertEqual([c["id"] for c in reference_cases(self.truth, "GW+2")][-1], "GW+2")
        report = {"matched_reference_zones": ["GW+2"], "reported_chassis_contact": False}
        parked = scenario_check(case, {"status": "parked", "reason": "ok"}, report)
        self.assertEqual((parked["target_bay_outcome"], parked["matches_expected"]), ("ACCEPT", True))
        failed = scenario_check(self.cases["GW-1"], {"status": "failed", "reason": "x"},
                                {"reported_chassis_contact": False})
        self.assertEqual((failed["target_bay_outcome"], failed["matches_expected"]), ("REJECT", True))


if __name__ == "__main__":
    unittest.main()
