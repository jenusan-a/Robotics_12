"""Offline replay of recorded runs: parsing, key moments and image export."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

from parking_system.wp4_evaluation import run_replay

COLUMNS = ["sim_s", "phase", "guard", "odom_x", "odom_y", "odom_heading", "odom_v",
           "world_rear_x", "world_rear_y", "world_heading"]


def write_run(folder, truth_inline=True, with_map=True):
    rows, x, t = [], 0.0, 0.0
    for v, seconds in ((1.0, 6.0), (0.0, 3.0), (-0.5, 4.0)):
        for _ in range(int(seconds/0.1)):
            t += 0.1
            x += v*0.1
            world = (x+10.0, -5.0, 0.0) if truth_inline else ("", "", "")
            rows.append([round(t, 3), "executing_survey" if v >= 0 else "executing_recovery",
                         "motion_clear" if v else "commanded_stop", x, 0.0, 0.0, v, *world])
    with open(folder/"run.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
    events = [{"sim_s": 6.2, "event": "execution_interrupted", "reason": "commanded_stop"},
              {"sim_s": 7.0, "event": "survey_target_rejected", "reason": "occupied_sweep"},
              {"sim_s": 7.5, "event": "survey_target_rejected", "reason": "occupied_sweep"},
              {"sim_s": 9.1, "event": "local_recovery", "direction": -1, "goal": [3.0, 0.0, 0.0]},
              {"sim_s": 13.0, "event": "failed", "detail": "no_new_reachable_observation_or_verified_bay"}]
    (folder/"decisions.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
    (folder/"result.json").write_text(json.dumps({"status": "failed",
                                                  "reason": "no_new_reachable_observation_or_verified_bay"}))
    if not truth_inline:
        with open(folder/"ground_truth.csv", "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["stamp_s", "world_rear_x", "world_rear_y", "world_heading"])
            writer.writerows([[r[0], r[3]+10.0, -5.0, 0.0] for r in rows])
    if with_map:
        width, height = 80, 40
        image = bytes([254])*(width*height)
        (folder/"parking_map.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode()+image)
        (folder/"parking_map.yaml").write_text("image: parking_map.pgm\nresolution: 0.12\n"
                                               "origin: [-2.4, -2.4, 0.0]\n")
    return rows


def add_mission_columns(folder, frame="map", offset=(1.0, 2.0)):
    """Append mission_* columns: the odom pose shifted by offset, empty on the first row (before SLAM)."""
    with open(folder/"run.csv", newline="") as handle:
        rows = list(csv.reader(handle))
    header, body = rows[0], rows[1:]
    x, y, yaw = (header.index(k) for k in ("odom_x", "odom_y", "odom_heading"))
    out = [header+["mission_frame", "mission_x", "mission_y", "mission_heading"]]
    for i, row in enumerate(body):
        pose = ["", "", ""] if i == 0 else [float(row[x])+offset[0], float(row[y])+offset[1], row[yaw]]
        out.append(row+[frame, *pose])
    with open(folder/"run.csv", "w", newline="") as handle:
        csv.writer(handle).writerows(out)


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_loads_samples_events_result_and_map(self):
        rows = write_run(self.folder)
        run = run_replay.load(self.folder)
        self.assertEqual(len(run.samples), len(rows))
        self.assertEqual(run.result["status"], "failed")
        self.assertEqual(run.map_image.shape, (40, 80))
        self.assertAlmostEqual(run.map_extent[1]-run.map_extent[0], 80*0.12)
        self.assertEqual(len(run.truth), len(rows))

    def test_direction_segments_split_forward_stop_and_reverse(self):
        write_run(self.folder)
        kinds = [s["kind"] for s in run_replay.direction_segments(run_replay.load(self.folder).samples)]
        self.assertEqual(kinds, ["forward", "stopped", "reverse"])

    def test_key_moments_report_stop_reversal_recovery_and_outcome(self):
        write_run(self.folder)
        moments, rejected = run_replay.key_moments(run_replay.load(self.folder))
        kinds = [m["kind"] for m in moments]
        self.assertEqual(kinds, ["stopped", "interrupted", "reversing", "recovery", "failed"])
        self.assertIn("commanded_stop", moments[0]["detail"])
        self.assertAlmostEqual(float(moments[2]["detail"].split()[0]), 2.0, delta=0.15)
        self.assertEqual(moments[3]["detail"], "reverse")
        self.assertEqual(rejected, {"occupied_sweep": 2})
        self.assertEqual(moments, sorted(moments, key=lambda m: m["t"]))

    def test_ground_truth_from_separate_recorder_file(self):
        write_run(self.folder, truth_inline=False)
        run = run_replay.load(self.folder)
        self.assertTrue(run.truth)
        aligned = run_replay.truth_in_odom(run)
        start = run.samples[0]
        self.assertAlmostEqual(aligned[0][1], start["x"], places=6)
        self.assertAlmostEqual(aligned[-1][1], run.samples[-1]["x"], places=6)

    def test_runs_without_truth_or_map_still_load(self):
        write_run(self.folder, truth_inline=False, with_map=False)
        (self.folder/"ground_truth.csv").unlink()
        run = run_replay.load(self.folder)
        self.assertEqual(run.truth, [])
        self.assertIsNone(run.map_image)
        self.assertEqual(run_replay.truth_in_odom(run), [])

    def test_path_is_drawn_from_odometry_without_mission_columns(self):
        rows = write_run(self.folder)
        run = run_replay.load(self.folder)
        self.assertEqual(run.frame, "odom")
        self.assertEqual([s["x"] for s in run.samples], [r[3] for r in rows])

    def test_path_is_drawn_in_the_mission_frame_when_logged(self):
        rows = write_run(self.folder)
        add_mission_columns(self.folder)
        run = run_replay.load(self.folder)
        self.assertEqual(run.frame, "map")
        self.assertEqual(len(run.samples), len(rows)-1)
        self.assertAlmostEqual(run.samples[0]["x"], rows[1][3]+1.0)
        self.assertAlmostEqual(run.samples[0]["y"], 2.0)
        aligned = run_replay.truth_in_odom(run)
        self.assertAlmostEqual(aligned[-1][1], run.samples[-1]["x"], places=6)
        self.assertAlmostEqual(aligned[-1][2], run.samples[-1]["y"], places=6)

    def test_odom_mission_frame_keeps_the_odometry_path(self):
        rows = write_run(self.folder)
        add_mission_columns(self.folder, frame="odom")
        run = run_replay.load(self.folder)
        self.assertEqual(run.frame, "odom")
        self.assertEqual([s["x"] for s in run.samples], [r[3] for r in rows])

    def test_label_groups_merge_moments_in_the_same_place(self):
        write_run(self.folder)
        run = run_replay.load(self.folder)
        moments = [{"t": 6.2}, {"t": 6.3}, {"t": 13.0}]
        groups = run_replay.label_groups(run, moments)
        self.assertEqual([g["text"] for g in groups], ["1-2", "3"])

    def test_footprint_outline_follows_heading(self):
        sample = {"x": 0.0, "y": 0.0, "yaw": math.pi}
        corners = run_replay.outline(sample, (-0.5, 2.5, 1.0))
        xs = [c[0] for c in corners]
        self.assertAlmostEqual(min(xs), -2.5)
        self.assertAlmostEqual(max(xs), 0.5)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "matplotlib not installed")
    def test_exports_overview_and_snapshot_images(self):
        write_run(self.folder)
        run = run_replay.load(self.folder)
        shape = run_replay.footprint()
        run_replay.render_overview(run, self.folder/"replay.png", shape)
        run_replay.render_snapshot(run, 8.0, self.folder/"snapshot.png", shape)
        for name in ("replay.png", "snapshot.png"):
            self.assertTrue((self.folder/name).read_bytes().startswith(b"\x89PNG"))


if __name__ == "__main__":
    unittest.main()
