"""Localisation report: Markov handover timing and particle-filter error against ground truth."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

from parking_system.wp4_evaluation import localisation as report

COLUMNS = ["sim_s", "odom_x", "odom_y", "odom_heading", "world_rear_x", "world_rear_y", "world_heading",
           "navigation_source", "nav_map_x", "nav_map_y", "nav_map_heading"]
WORLD_FROM_MAP = (-30.0, -9.0, 0.0)


def write_run(folder, pf_bias=0.2, truth_inline=True, mission_bias=None):
    rows = []
    for i in range(300):
        t = round(0.1*(i+1), 2)
        x = 0.5*t
        source = "slam_toolbox" if t < 10.0 else "particle_filter"
        bias = 0.0 if source == "slam_toolbox" else pf_bias
        world = (WORLD_FROM_MAP[0]+x, WORLD_FROM_MAP[1], 0.0)
        odom = (x*1.01, 0.0, 0.0)
        rows.append([t, *odom, *(world if truth_inline else ("", "", "")), source, x+bias, 0.0, 0.0])
        if mission_bias is not None:
            rows[-1] += ["map", *(("", "", "") if i == 0 else (x+mission_bias, 0.0, 0.0))]
    with open(folder/"run.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(COLUMNS+(["mission_frame", "mission_x", "mission_y", "mission_heading"]
                                 if mission_bias is not None else []))
        writer.writerows(rows)
    if not truth_inline:
        with open(folder/"ground_truth.csv", "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["stamp_s", "world_rear_x", "world_rear_y", "world_heading"])
            writer.writerows([[r[0], WORLD_FROM_MAP[0]+0.5*r[0], WORLD_FROM_MAP[1], 0.0] for r in rows])
    events = [{"sim_s": 8.0, "event": "markov_localization_started", "initial_offset": [0.6, 0.3, 0.1]},
              {"sim_s": 8.9, "event": "markov_initialized_particles"},
              {"sim_s": 10.0, "event": "particle_pose_enabled_for_navigation"},
              {"sim_s": 12.0, "event": "particle_tracking", "scan_match": 0.9, "cluster_mass": 1.0},
              {"sim_s": 14.0, "event": "particle_tracking", "scan_match": 0.7, "cluster_mass": 0.8},
              {"sim_s": 20.0, "event": "particle_relocalizing"}]
    (folder/"decisions.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
    (folder/"result.json").write_text(json.dumps({"status": "parked"}))


class LocalisationReportTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_reports_seed_offset_handover_and_events(self):
        write_run(self.folder)
        result, *_ = report.analyse(self.folder)
        self.assertAlmostEqual(result["seed_offset_m"], math.hypot(0.6, 0.3))
        self.assertAlmostEqual(result["seed_offset_deg"], math.degrees(0.1))
        self.assertAlmostEqual(result["handover_s"], 0.9)
        self.assertEqual(result["navigation_on_pf_s"], 10.0)
        self.assertEqual(result["relocalisations"], 1)
        self.assertAlmostEqual(result["scan_match_mean"], 0.8)
        self.assertEqual(result["cluster_mass_min"], 0.8)

    def test_particle_filter_error_is_measured_against_ground_truth(self):
        write_run(self.folder, pf_bias=0.2)
        result, series, *_ = report.analyse(self.folder)
        self.assertAlmostEqual(result["pf_rmse_m"], 0.2, places=6)
        self.assertAlmostEqual(result["pf_max_m"], 0.2, places=6)
        self.assertEqual(result["pf_samples"], sum(e["pf_error"] is not None for e in series))
        self.assertAlmostEqual(result["odom_final_m"], 0.01*(15.0-0.05), places=6)

    def test_converged_time_needs_the_error_to_stay_low(self):
        write_run(self.folder, pf_bias=0.1)
        result, *_ = report.analyse(self.folder)
        self.assertAlmostEqual(result["converged_s"], 10.0)
        write_run(self.folder, pf_bias=0.5)
        result, *_ = report.analyse(self.folder)
        self.assertIsNone(result["converged_s"])

    def test_ground_truth_from_separate_recorder_file(self):
        write_run(self.folder, pf_bias=0.2, truth_inline=False)
        result, *_ = report.analyse(self.folder)
        self.assertAlmostEqual(result["pf_rmse_m"], 0.2, places=6)

    def test_runs_without_ground_truth_report_events_only(self):
        write_run(self.folder, truth_inline=False)
        (self.folder/"ground_truth.csv").unlink()
        result, series, *_ = report.analyse(self.folder)
        self.assertEqual(series, [])
        self.assertNotIn("pf_rmse_m", result)
        self.assertAlmostEqual(result["handover_s"], 0.9)

    def test_raw_filter_estimate_is_measured_separately_from_the_navigation_pose(self):
        write_run(self.folder, pf_bias=0.0)
        events = [json.loads(line) for line in (self.folder/"decisions.jsonl").read_text().splitlines()]
        odom_x = 0.5*20.0*1.01
        events += [{"sim_s": 20.0, "event": "particle_tracking", "sensor_stamp": 20.0,
                    "map_laser_pose": [10.0+0.5+0.3, 0.0, 0.0], "odom_laser_pose": [odom_x+0.5, 0.0, 0.0]},
                   {"sim_s": 9.0, "event": "markov_search", "sensor_stamp": 9.0,
                    "map_laser_pose": [4.5+0.5+2.0, 0.0, 0.0], "odom_laser_pose": [0.5*9.0*1.01+0.5, 0.0, 0.0]}]
        (self.folder/"decisions.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
        result, _, _, raw = report.analyse(self.folder)
        self.assertAlmostEqual(result["raw_pf_final_m"], 0.3, places=6)
        self.assertAlmostEqual(result["markov_final_m"], 2.0, places=6)
        self.assertAlmostEqual(result["pf_rmse_m"], 0.0, places=6)
        self.assertEqual([r["stage"] for r in raw], ["particle", "markov"])

    def test_mission_pose_error_is_reported_when_logged(self):
        write_run(self.folder, pf_bias=0.2, mission_bias=0.1)
        result, series, *_ = report.analyse(self.folder)
        self.assertAlmostEqual(result["mission_rmse_m"], 0.1, places=6)
        self.assertAlmostEqual(result["mission_final_m"], 0.1, places=6)
        self.assertEqual(result["mission_samples"], len(series)-1)
        self.assertAlmostEqual(result["pf_rmse_m"], 0.2, places=6)
        table = report.markdown_table([result])
        self.assertIn("Mission pose RMSE (m)", table)
        self.assertEqual(table.splitlines()[-1].count("|"), len(report.COLUMNS+report.MISSION_COLUMNS)+1)

    def test_runs_without_mission_columns_report_no_mission_pose(self):
        write_run(self.folder)
        result, series, *_ = report.analyse(self.folder)
        self.assertFalse(any(k.startswith("mission") for k in result))
        self.assertFalse(any("mission_error" in e for e in series))
        self.assertEqual(report.markdown_table([result]).splitlines()[0].count("|"), len(report.COLUMNS)+1)

    def test_markdown_table_has_a_row_per_run(self):
        write_run(self.folder)
        table = report.markdown_table([report.analyse(self.folder)[0]]*2)
        self.assertEqual(len(table.splitlines()), 4)
        self.assertIn("0.20", table)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib not installed")
    def test_plot_writes_a_png(self):
        write_run(self.folder)
        report.plot([report.analyse(self.folder)], self.folder/"localisation.png")
        self.assertTrue((self.folder/"localisation.png").read_bytes().startswith(b"\x89PNG"))


if __name__ == "__main__":
    unittest.main()
