"""Ground-truth recording schema, alignment, evaluator parity and run-directory checks."""
import ast
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from parking_system.wp4_evaluation.ground_truth_io import (GroundTruthWriter, align_ground_truth, pose_record,
                                                         read_ground_truth)
from parking_system.wp4_evaluation.compare_ground_truth import compare
from parking_system.wp4_evaluation.evaluate_run import evaluate


def record(stamp, x=0., heading=0.):
    sec=int(stamp)
    return pose_record(sec,round((stamp-sec)*1e9),stamp,'world','truth_rear_axle',
                       (x,2.,.3),(0.,0.,math.sin(heading/2),math.cos(heading/2)))


class GroundTruthTests(unittest.TestCase):
    def make_csv(self, path, records):
        writer=GroundTruthWriter(path)
        for row in records:writer.write(row)
        writer.close()
        return read_ground_truth(path)

    def test_round_trip_keeps_raw_pose_source_stamp_and_zero_heading(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.25)])
            self.assertEqual(float(records[0]['stamp_s']),1.25)
            self.assertEqual(float(records[0]['world_heading']),0.)
            self.assertEqual(records[0]['child_frame_id'],'truth_rear_axle')
            self.assertEqual(float(records[0]['z_m']),.3)

    def test_causal_hold_never_uses_a_future_sample(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.,3.),record(1.2,9.)])
            rows=[{'sim_s':'1.1'},{'sim_s':'1.2'}]
            result=align_ground_truth(rows,records)
            self.assertEqual([float(r['world_rear_x']) for r in result],[3.,9.])
            self.assertNotIn('world_rear_x',rows[0])

    def test_subnanosecond_rounding_does_not_admit_a_future_pose(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.1,3.),record(1.2+1e-9,9.)])
            self.assertEqual(float(align_ground_truth([{'sim_s':'1.2'}],records)[0]['world_rear_x']),3.)

    def test_exact_embedded_source_stamp_wins_over_mission_time(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.,3.),record(1.2,9.)])
            row=dict(sim_s='1.21',world_stamp_s='1.0',world_rear_x='3',world_rear_y='2',world_heading='0')
            self.assertEqual(float(align_ground_truth([row],records)[0]['world_rear_x']),3.)
            for missing in ('1.1','1.000000001'):
                row['world_stamp_s']=missing
                with self.assertRaises(ValueError):align_ground_truth([row],records)

    def test_stale_data_and_no_overlap_are_reported(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.)])
            for row in ({'sim_s':'2.'},{'sim_s':'.5'}):
                with self.assertRaises(ValueError):align_ground_truth([row],records,max_age_s=.2)

    def test_startup_blank_rows_are_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            records=self.make_csv(Path(tmp)/'truth.csv',[record(1.)])
            blank=dict(sim_s='.5',world_rear_x='',world_rear_y='',world_heading='',world_stamp_s='')
            aligned=align_ground_truth([blank,dict(sim_s='1.1')],records)
            self.assertEqual(aligned[0],blank)

    def test_invalid_orientation_frame_order_and_nonfinite_pose_are_rejected(self):
        with self.assertRaises(ValueError):
            pose_record(0,0,0.,'world','rear',(0.,0.,0.),(0.,0.,0.,0.))
        for records in ([record(1.),record(1.)],[record(2.),record(1.)],
                        [{**record(1.),'frame_id':'odom'}],[{**record(1.),'world_rear_x':math.nan}]):
            with tempfile.TemporaryDirectory() as tmp, self.assertRaises(ValueError):
                self.make_csv(Path(tmp)/'truth.csv',records)

    def test_writer_does_not_overwrite_an_existing_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'truth.csv'
            self.make_csv(path,[record(1.)])
            before=path.read_bytes()
            with self.assertRaises(FileExistsError):GroundTruthWriter(path)
            self.assertEqual(path.read_bytes(),before)

    def test_mission_does_not_subscribe_to_truth(self):
        for name in ('mission.py','run_evidence.py'):
            tree=ast.parse((ROOT/'parking_system/integration'/name).read_text())
            strings=[n.value for n in ast.walk(tree) if isinstance(n,ast.Constant) and isinstance(n.value,str)]
            self.assertNotIn('/parking/evaluation_pose',strings)
            attrs=[n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute)]
            self.assertNotIn('truth',attrs)

    def test_complete_evaluator_report_matches_and_auto_loads_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            fields=('sim_s','phase','guard','odom_x','odom_y','odom_heading','odom_v',
                    'world_rear_x','world_rear_y','world_heading','world_stamp_s','steering_left','steering_right')
            samples=[]
            for stamp in (1.,1.2,1.4):
                samples.append(dict(sim_s=str(stamp),phase='surveying',guard='motion_clear',
                                    odom_x=str(stamp),odom_y='0.',odom_heading='0.',odom_v='.2',
                                    world_rear_x=str(stamp),world_rear_y='2.',world_heading='0.',
                                    world_stamp_s=str(stamp),steering_left='0.',steering_right='0.'))
            with (run/'run.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(samples)
            (run/'result.json').write_text(json.dumps(dict(status='interrupted',reason='test_window',inspections={})))
            (run/'decisions.jsonl').write_text('')
            self.make_csv(run/'ground_truth.csv',[record(s,s) for s in (1.,1.2,1.4)])
            result=compare(run,ROOT)
            self.assertTrue(result['identical'],result['mismatches'])
            for row in samples:
                for field in ('world_rear_x','world_rear_y','world_heading','world_stamp_s'):row[field]=''
            with (run/'run.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(samples)
            self.assertEqual(evaluate(run,ROOT),result['embedded_report'])

    def test_nonmonotonic_or_nonfinite_mission_times_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            truth=self.make_csv(Path(tmp)/'truth.csv',[record(1.),record(1.2)])
            for times in ((1.2,1.1),(1.1,1.1),(1.1,math.nan)):
                with self.subTest(times=times), self.assertRaises(ValueError):
                    align_ground_truth([{'sim_s':str(t)} for t in times],truth)

    def test_partial_embedded_poses_cannot_silently_remove_samples(self):
        with tempfile.TemporaryDirectory() as tmp:
            truth=self.make_csv(Path(tmp)/'truth.csv',[record(1.),record(1.2)])
            complete=dict(sim_s='1.',world_stamp_s='1.',world_rear_x='0.',world_rear_y='2.',world_heading='0.')
            broken={**complete,'sim_s':'1.2','world_stamp_s':'1.2','world_heading':''}
            with self.assertRaises(ValueError):align_ground_truth([complete,broken],truth)

    @patch('parking_system.wp4_evaluation.compare_ground_truth.evaluate')
    def test_missing_report_key_is_not_equal_to_present_none(self,evaluate):
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)
            (run/'ground_truth.csv').touch()
            evaluate.side_effect=[{'optional_metric':None},{}]
            self.assertFalse(compare(run,ROOT)['identical'])

    def test_clock_reset_metadata_prevents_evaluating_mixed_epochs(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'truth.csv'
            self.make_csv(path,[record(1.)])
            path.with_suffix('.metadata.json').write_text(json.dumps({'clock_reset_detected':True}))
            with self.assertRaises(ValueError):read_ground_truth(path)

    def test_recorder_latches_clock_reset_and_stops_appending(self):
        tree=ast.parse((ROOT/'parking_system/integration/ground_truth_recorder.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='GroundTruthRecorder')
        methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ('on_pose','save_metadata','close')]
        namespace=dict(pose_record=pose_record,json=json)
        exec(compile(ast.Module(body=methods,type_ignores=[]),'record_ground_truth.py','exec'),namespace)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'truth.csv'
            clock=[1_000_000_000]
            node=SimpleNamespace(writer=GroundTruthWriter(path),last_stamp=-math.inf,last_received=-math.inf,
                                 clock_reset_detected=False,rejected=0,
                                 get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=clock[0])),
                                 get_logger=lambda:SimpleNamespace(error=lambda message:None))
            node.save_metadata=lambda:namespace['save_metadata'](node)
            def message(sec,nanosec=0):
                return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nanosec),frame_id='world'),
                                       child_frame_id='truth_rear_axle',pose=SimpleNamespace(pose=SimpleNamespace(
                                           position=SimpleNamespace(x=0.,y=0.,z=0.),
                                           orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))))
            namespace['on_pose'](node,message(1))
            clock[0]=100_000_000
            namespace['on_pose'](node,message(0,100_000_000))
            self.assertTrue(node.clock_reset_detected)
            with self.assertRaises(ValueError):read_ground_truth(path)
            clock[0]=2_000_000_000
            namespace['on_pose'](node,message(2))
            self.assertEqual(node.writer.count,1)
            namespace['close'](node)
            self.assertEqual(json.loads(path.with_suffix('.metadata.json').read_text())['rejected'],2)


RUN_FIELDS = ("sim_s", "phase", "guard", "odom_x", "odom_y", "odom_heading", "odom_v",
          "world_rear_x", "world_rear_y", "world_heading", "odom_stamp_s", "world_stamp_s",
          "steering_left", "steering_right", "navigation_source",
          "mission_frame", "mission_x", "mission_y", "mission_heading")
WORLD = ("world_rear_x", "world_rear_y", "world_heading", "world_stamp_s")


def truth_record(stamp, x, y):
    sec = int(stamp)
    return pose_record(sec, round((stamp-sec)*1e9), stamp, "world", "truth_rear_axle", (x, y, 0.0), (0.0, 0.0, 0.0, 1.0))


def write_run(run, embedded):
    """A map-frame run: target_map plus mission_* columns, odom offset from map by 1 m in x."""
    rows = []
    for i, stamp in enumerate((1.0, 1.2, 1.4, 1.6)):
        world_x, world_y = 5.0+0.1*i, 3.0
        rows.append(dict(sim_s=str(stamp), phase="executing_parking", guard="motion_clear",
                         odom_x=str(0.1*i), odom_y="0.0", odom_heading="0.0", odom_v="0.1",
                         world_rear_x=str(world_x) if embedded else "", world_rear_y=str(world_y) if embedded else "",
                         world_heading="0.0" if embedded else "", odom_stamp_s=str(stamp),
                         world_stamp_s=str(stamp) if embedded else "", steering_left="0.0", steering_right="0.0",
                         navigation_source="", mission_frame="map", mission_x=str(1.0+0.1*i), mission_y="0.0",
                         mission_heading="0.0"))
    with (run/"run.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=RUN_FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    (run/"result.json").write_text(json.dumps(dict(status="parked", reason="test", target_map=[1.3, 0.0, 0.0])))
    (run/"decisions.jsonl").write_text(json.dumps(dict(sim_s=1.0, event="executing_parking")) + "\n")


def write_truth(path):
    writer = GroundTruthWriter(path)
    for i, stamp in enumerate((1.0, 1.2, 1.4, 1.6)):
        writer.write(truth_record(stamp, 5.0+0.1*i, 3.0))
    writer.close()


class MapFrameParityTests(unittest.TestCase):
    def test_sidecar_and_embedded_poses_give_the_same_map_frame_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            write_run(run, embedded=True)
            write_truth(run/"ground_truth.csv")
            result = compare(run, ROOT)
            self.assertTrue(result["identical"], result["mismatches"])
            self.assertIn("world_position_error_m", result["embedded_report"])
            self.assertLess(result["embedded_report"]["world_position_error_m"], 1e-9)

    def test_map_frame_run_without_embedded_poses_is_scored_from_the_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            write_run(run, embedded=True)
            embedded = evaluate(run, ROOT, embedded_truth=True)
            write_run(run, embedded=False)
            with self.assertRaises(ValueError):
                evaluate(run, ROOT)  # no embedded poses and no sidecar: nothing to score
            write_truth(run/"ground_truth.csv")
            self.assertEqual(evaluate(run, ROOT), embedded)


class RunEvidenceTests(unittest.TestCase):
    def test_launch_directory_is_used_and_world_columns_stay_empty(self):
        from parking_system.integration.run_evidence import RunEvidence

        def stamped(**fields):
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)), **fields)

        pose = SimpleNamespace(position=SimpleNamespace(x=0.5, y=0.0),
                               orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
        odometry = stamped(pose=SimpleNamespace(pose=pose),
                           twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.1),
                                                                       angular=SimpleNamespace(z=0.0))))
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)/"shared_run"
            run.mkdir()  # created by the launch file before the mission starts
            (run/"ground_truth.csv").write_text("recorder output\n")
            evidence = RunEvidence(Path(tmp)/"unused_root", str(run))
            self.assertEqual(evidence.output, run)
            evidence.log_sample(1.0, odometry, phase="surveying", guard="motion_clear", requested=(0.1, 0.0),
                                final_command=None, joint_states=None, imu=None, navigation_alignment=None,
                                using_particle_pose=False, mission_frame="map", mission_alignment=(1.0, 0.0, 0.0))
            evidence.close()
            with (run/"run.csv").open(newline="") as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual([row[k] for k in WORLD], ["", "", "", ""])
            self.assertEqual(row["mission_frame"], "map")
            self.assertTrue(math.isclose(float(row["mission_x"]), 1.5))
            self.assertEqual((run/"ground_truth.csv").read_text(), "recorder output\n")
            self.assertFalse((Path(tmp)/"unused_root").exists())


class LaunchWiringTests(unittest.TestCase):
    def test_recorder_and_mission_share_one_run_directory(self):
        text = (ROOT/"launch/autonomous_parking.launch.py").read_text()
        self.assertIn('DeclareLaunchArgument("record_ground_truth", default_value="true"', text)
        self.assertIn('"output_file": str(run_directory/"ground_truth.csv")', text)
        self.assertIn('"run_directory": str(run_directory)', text)
        self.assertIn('scripts/record_ground_truth.py', text)


if __name__ == "__main__":
    unittest.main()
