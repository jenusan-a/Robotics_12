"""Headless batch runner: launch handling, statuses, signals and scoring against scenario labels."""

import csv
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from parking_system.integration import batch_runner

PROJECT = Path(__file__).resolve().parents[1]
# Fake launcher that records its pid, then on SIGINT marks the stop and takes a while to exit.
SLOW_TO_STOP = """echo $$ > "$(dirname "$0")/launcher.pid"
trap 'touch "$(dirname "$0")/stopping"; sleep 1.5; kill $!; exit 0' INT
sleep 60 &
wait
"""
# Python driver that runs the batch with a fake launcher given as the first argument.
DRIVER = ("import sys; from pathlib import Path; from parking_system.integration import batch_runner as b; "
          "b.LAUNCHER = Path(sys.argv[1]); sys.exit(b.main(sys.argv[2:]))")


def result_script(result):
    return (f'dir="${{4#output_root:=}}/sample"\nmkdir -p "$dir"\n'
            f'echo {shlex.quote(json.dumps(result))} > "$dir/result.json"\n')


def write_launcher(folder, script):
    launcher = folder/"run_autonomous.sh"
    launcher.write_text(script)
    return launcher


def scenario_report(target, contact_free=True):
    return {"mission_status": "parked", "reported_chassis_contact": not contact_free,
            "scenario_check": {"target_bay_outcome": target, "contact_free": contact_free}}


def wait_for(path, seconds=10):
    deadline = time.monotonic()+seconds
    while not path.exists():
        if time.monotonic() > deadline:
            raise AssertionError(f"{path} never appeared")
        time.sleep(0.05)


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


class ExpectedOutcomeTests(unittest.TestCase):
    def test_labels_come_from_the_scenario_file(self):
        goals = batch_runner.expected_outcomes()
        for scenario in ("overview", "S1", "S6", "GW+1", "GW+2", "GE-1", "GE+1"):
            self.assertEqual(goals[scenario], "park", scenario)
        for scenario in ("S2", "S3", "S4", "S5", "GW-2", "GW-1"):
            self.assertEqual(goals[scenario], "not_park", scenario)

    def test_unknown_label_is_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"scenarios.json"
            path.write_text(json.dumps({"cases": [{"id": "S9", "expected": "MAYBE"}]}))
            with self.assertRaises(ValueError):
                batch_runner.expected_outcomes(path)

    def test_boundary_cases_are_accepted_as_scenarios(self):
        parser = batch_runner.build_parser(batch_runner.expected_outcomes())
        cases = ["GW-2", "GW-1", "GW+1", "GW+2", "GE-1", "GE+1"]
        self.assertEqual(parser.parse_args(["--scenarios", *cases]).scenarios, cases)


class ScoreTests(unittest.TestCase):
    def test_correct_rejection_passes_even_if_the_car_parks_elsewhere(self):
        self.assertEqual(batch_runner.score("not_park", "parked", scenario_report("REJECT"), False),
                         ("pass", False, True))
        self.assertEqual(batch_runner.score("not_park", "mission_timeout", scenario_report("REJECT"), False)[0],
                         "pass")

    def test_parking_in_a_bay_that_must_be_rejected_fails(self):
        self.assertEqual(batch_runner.score("not_park", "parked", scenario_report("ACCEPT"), False)[0], "fail")

    def test_must_park_case_needs_its_own_bay_without_contact(self):
        self.assertEqual(batch_runner.score("park", "parked", scenario_report("ACCEPT"), False)[0], "pass")
        self.assertEqual(batch_runner.score("park", "parked", scenario_report("REJECT"), False)[0], "fail")
        self.assertEqual(batch_runner.score("park", "parked", scenario_report("ACCEPT", False), False)[0], "fail")
        self.assertEqual(batch_runner.score("park", "mission_timeout", scenario_report("REJECT"), False)[0], "fail")

    def test_exploration_parks_in_any_reference_bay(self):
        report = {"mission_status": "parked", "reported_chassis_contact": False, "matched_reference_zones": ["S1"]}
        self.assertEqual(batch_runner.score("park", "parked", report, True), ("pass", True, True))
        report["matched_reference_zones"] = []
        self.assertEqual(batch_runner.score("park", "parked", report, True)[0], "fail")

    def test_runs_cut_short_by_the_batch_never_pass(self):
        report = scenario_report("REJECT")
        for status in ("wall_timeout", "launch_error", "error"):
            self.assertEqual(batch_runner.score("not_park", status, report, False)[0], "fail", status)
            self.assertEqual(batch_runner.score("not_park", status, None, False)[0], "fail", status)
        self.assertEqual(batch_runner.score("not_park", "interrupted", report, False)[0], "unscored")

    def test_finished_run_without_evaluation_is_unscored(self):
        self.assertEqual(batch_runner.score("park", "parked", None, False), ("unscored", None, None))


class RunCaseTests(unittest.TestCase):
    def attempt(self, script, timeout=5):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)/"01-S1"
            launcher = write_launcher(Path(directory), script)
            outcome = batch_runner.run_case(launcher, folder, "S1", timeout, {})
            self.assertEqual(outcome, json.loads((folder/"outcome.json").read_text()))
            self.assertIn("gui:=false rviz:=false scenario:=S1", (folder/"command.txt").read_text())
            self.assertTrue((folder/"launch.log").exists())
            return outcome

    def test_finished_mission_stops_the_running_launcher(self):
        outcome = self.attempt(result_script({"status": "parked", "reason": "standstill", "sim_s": 80.0})
                               + "exec sleep 60\n")
        self.assertEqual((outcome["status"], outcome["mission_sim_s"]), ("parked", 80.0))
        self.assertLess(outcome["outcome_wall_s"], outcome["elapsed_wall_s"])

    def test_mission_timeout_is_its_own_status(self):
        outcome = self.attempt(result_script({"status": "failed", "reason": "mission_timeout"}))
        self.assertEqual(outcome["status"], "mission_timeout")

    def test_wall_clock_limit_is_its_own_status(self):
        # The mission writes an interrupted result while the launch shuts down.
        result = {"status": "interrupted", "reason": "launch_stopped_before_completion", "sim_s": 567.15}
        script = (f"on_int() {{\n{result_script(result)}kill $!\nexit 0\n}}\n"
                  "trap 'on_int \"$@\"' INT\nsleep 60 &\nwait\n")
        outcome = self.attempt(script, timeout=1)
        self.assertEqual((outcome["status"], outcome["mission_status"]), ("wall_timeout", "interrupted"))
        self.assertEqual(outcome["mission_sim_s"], 567.15)

    def test_launch_error(self):
        self.assertEqual(self.attempt("exit 2")["status"], "launch_error")


class BatchTests(unittest.TestCase):
    def test_batch_scores_every_run_and_writes_summaries(self):
        script = """if [ "$3" = scenario:=S3 ]; then exit 2; fi
dir="${4#output_root:=}/sample"
mkdir -p "$dir"
printf '{"status":"parked","reason":"%s"}\\n' "$3" > "$dir/result.json"
"""
        with tempfile.TemporaryDirectory() as directory:
            launcher = write_launcher(Path(directory), script)
            batch, outcomes, stopped = batch_runner.run_batch(
                ["S3", "S1"], 2, 5, Path(directory)/"out", launcher, {"S1": "park", "S3": "not_park"})
            self.assertIsNone(stopped)
            self.assertEqual([row["status"] for row in outcomes], ["launch_error", "parked"]*2)
            # No run.csv in the fake mission: the finished runs are recorded but unscored.
            self.assertEqual([row["verdict"] for row in outcomes], ["fail", "unscored"]*2)
            self.assertIn("Evaluation failed", (batch/"02-S1/evaluation.log").read_text())
            self.assertIn("no mission result.json", (batch/"01-S3/evaluation.log").read_text())
            self.assertEqual(json.loads((batch/"summary.json").read_text()), outcomes)
            with (batch/"summary.csv").open(newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([(row["run"], row["scenario"], row["expected"]) for row in rows],
                             [("1", "S3", "not_park"), ("2", "S1", "park"), ("3", "S3", "not_park"),
                              ("4", "S1", "park")])


class SignalTests(unittest.TestCase):
    def start(self, directory):
        launcher = write_launcher(directory, SLOW_TO_STOP)
        runner = subprocess.Popen([sys.executable, "-B", "-c", DRIVER, str(launcher), "--scenarios", "S1", "S2",
                                   "--timeout", "30", "--output", str(directory/"out")],
                                  cwd=PROJECT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        wait_for(directory/"launcher.pid")
        return runner, int((directory/"launcher.pid").read_text())

    def finish(self, directory, runner, launcher_pid, signum):
        output, _ = runner.communicate(timeout=30)
        self.assertEqual(runner.returncode, 130, output)
        self.assertFalse(alive(launcher_pid))
        outcome, = [json.loads(path.read_text()) for path in directory.glob("out/batch-*/*/outcome.json")]
        self.assertEqual((outcome["scenario"], outcome["status"], outcome["verdict"]),
                         ("S1", "interrupted", "unscored"))
        self.assertEqual(outcome["reason"], f"batch stopped by {signal.Signals(signum).name}")
        summary, = directory.glob("out/batch-*/summary.json")
        self.assertEqual(json.loads(summary.read_text()), [outcome])

    def test_sigterm_and_sighup_stop_the_launch_and_the_batch(self):
        for signum in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
            with self.subTest(signal=signum.name), tempfile.TemporaryDirectory() as directory:
                directory = Path(directory)
                runner, launcher_pid = self.start(directory)
                runner.send_signal(signum)
                self.finish(directory, runner, launcher_pid, signum)

    def test_second_interrupt_during_cleanup_keeps_the_outcome(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            runner, launcher_pid = self.start(directory)
            runner.send_signal(signal.SIGINT)
            wait_for(directory/"stopping")
            runner.send_signal(signal.SIGINT)
            self.finish(directory, runner, launcher_pid, signal.SIGINT)


if __name__ == "__main__":
    unittest.main()
