"""Run parking scenarios headless one after another and score each against its expected outcome.

Each run starts run_autonomous.sh in its own process group, waits for the
mission's result.json or the batch wall-clock limit, stops the launch, then
scores the recording with the WP4 evaluator against the scenario's label in
config/parking_scenarios.json.
"""

import argparse
from contextlib import contextmanager
import csv
from itertools import chain, repeat
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import tempfile
import time

from .. import PROJECT_ROOT
from ..wp4_evaluation.evaluate_run import evaluate

LAUNCHER = PROJECT_ROOT/"run_autonomous.sh"
SCENARIO_FILE = PROJECT_ROOT/"config/parking_scenarios.json"
EXPLORATION = "overview"
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
# Statuses where the mission ended on its own; only these can pass.
FINISHED = ("parked", "failed", "mission_timeout")
# Scenario labels mapped to what the car must do with the scenario's own bay.
LABEL_GOAL = {"ACCEPT": "park", "WAIT_WHILE_BLOCKED": "park", "REJECT": "not_park"}
SUMMARY_COLUMNS = ("run", "scenario", "expected", "status", "reason", "verdict", "parked_in_bay",
                   "contact_free", "mission_status", "mission_sim_s", "outcome_wall_s", "elapsed_wall_s",
                   "directory", "git_commit", "git_tracked_changes")


def say(text):
    """Print progress; a closed terminal (after SIGHUP) must not stop the batch."""
    try:
        print(text, flush=True)
    except OSError:
        pass


class StopRequest:
    """Records the first stop signal; nothing is interrupted, the runner checks it between steps."""

    def __init__(self):
        self.signum = None

    def __call__(self, signum, _frame):
        if self.signum is None:
            self.signum = signum
            say(f"\n{signal.Signals(signum).name} received: stopping the launch and saving the outcome.")

    @property
    def name(self):
        return signal.Signals(self.signum).name if self.signum else None


@contextmanager
def handle_stop_signals(request):
    """Route SIGINT, SIGTERM and SIGHUP to request while the batch runs."""
    saved = {signum: signal.signal(signum, request) for signum in STOP_SIGNALS}
    try:
        yield request
    finally:
        for signum, handler in saved.items():
            signal.signal(signum, handler)


def expected_outcomes(path=SCENARIO_FILE):
    """Scenario id -> 'park' or 'not_park' for its own bay; exploration must park in any bay."""
    goals = {EXPLORATION: "park"}
    for case in json.loads(Path(path).read_text())["cases"]:
        if case["expected"] not in LABEL_GOAL:
            raise ValueError(f"Scenario {case['id']} has an unknown label {case['expected']!r}")
        goals[case["id"]] = LABEL_GOAL[case["expected"]]
    return goals


def git_version(project):
    version = {"git_commit": None, "git_tracked_changes": None}

    def git(*args):
        return subprocess.run(["git", *args], cwd=project, capture_output=True, text=True,
                              check=True).stdout.strip()

    try:
        version["git_commit"] = git("rev-parse", "--verify", "HEAD")
        version["git_tracked_changes"] = bool(git("status", "--porcelain", "-uno"))
    except (OSError, subprocess.CalledProcessError):
        pass
    return version


def stop_group(process):
    """Stop the launch and every process it started: SIGINT, then SIGTERM, then SIGKILL."""
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
            deadline = time.monotonic()+grace
            while time.monotonic() < deadline:
                process.poll()
                os.killpg(process.pid, 0)
                time.sleep(0.1)
        except ProcessLookupError:
            break
    process.wait()


def read_result(root):
    """The mission's result.json under root, or None while it is missing or unreadable."""
    path = next(root.glob("*/result.json"), None)
    if path is None:
        return None
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def mission_status(result):
    status, reason = result["status"], result["reason"]
    if status == "failed" and reason == "mission_timeout":
        status = "mission_timeout"
    return status, reason


def run_case(launcher, folder, scenario, timeout, version, request=None):
    """Launch one headless mission, wait for its outcome, stop the launch and save outcome.json."""
    request = request or StopRequest()
    folder.mkdir(parents=True)
    root = folder/"mission"
    command = ["bash", str(launcher), "gui:=false", "rviz:=false", f"scenario:={scenario}",
               f"output_root:={root}"]
    (folder/"command.txt").write_text(shlex.join(command)+"\n")
    start = time.monotonic()
    process = None
    try:
        with (folder/"launch.log").open("w") as log:
            process = subprocess.Popen(command, cwd=launcher.parent, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            while True:
                exited = process.poll() is not None
                result = read_result(root)
                if result is not None:
                    status, reason = mission_status(result)
                    break
                if request.signum is not None:
                    status, reason = "interrupted", f"batch stopped by {request.name}"
                    break
                if exited:
                    status, reason = "launch_error", f"launcher exited {process.returncode} without result.json"
                    break
                remaining = timeout-(time.monotonic()-start)
                if remaining <= 0:
                    status, reason = "wall_timeout", f"batch wall-clock limit of {timeout} s reached"
                    break
                time.sleep(min(0.25, remaining))
    except (OSError, ValueError, KeyError, TypeError) as error:
        status, reason = "error", str(error)
    outcome_wall_s = round(time.monotonic()-start, 3)
    if process is not None:
        stop_group(process)
    result = read_result(root) or {}
    outcome = dict(scenario=scenario, status=status, reason=reason, timeout_s=timeout,
                   outcome_wall_s=outcome_wall_s, elapsed_wall_s=round(time.monotonic()-start, 3),
                   directory=folder.name, mission_status=result.get("status"),
                   mission_sim_s=result.get("sim_s"), **version)
    (folder/"outcome.json").write_text(json.dumps(outcome, indent=2)+"\n")
    return outcome


def score(goal, status, report, exploration):
    """Return (verdict, parked_in_bay, contact_free) for one run.

    A scenario run parks in its bay when the evaluator places the final
    footprint in that scenario's target zone; an exploration run when it
    parks in any reference bay. A pass needs the expected bay outcome,
    no chassis contact and a mission that ended on its own.
    """
    parked_in_bay = contact_free = None
    if report is not None and exploration:
        parked_in_bay = report["mission_status"] == "parked" and bool(report.get("matched_reference_zones"))
        contact_free = not report["reported_chassis_contact"]
    elif report is not None:
        check = report["scenario_check"]
        parked_in_bay, contact_free = check["target_bay_outcome"] == "ACCEPT", check["contact_free"]
    if status == "interrupted":
        verdict = "unscored"
    elif status not in FINISHED:
        verdict = "fail"
    elif report is None:
        verdict = "unscored"
    else:
        verdict = "pass" if parked_in_bay == (goal == "park") and contact_free else "fail"
    return verdict, parked_in_bay, contact_free


def evaluate_case(folder, outcome, goal, project=PROJECT_ROOT):
    """Score a saved run with the WP4 evaluator and add the verdict to outcome.json."""
    result = next((folder/"mission").glob("*/result.json"), None)
    report = None
    if result is None:
        (folder/"evaluation.log").write_text("Evaluation skipped: no mission result.json\n")
    else:
        scenario = None if outcome["scenario"] == EXPLORATION else outcome["scenario"]
        try:
            report = evaluate(result.parent, project, scenario)
        except Exception as error:  # noqa: BLE001 - an evaluator failure leaves the run unscored
            (folder/"evaluation.log").write_text(f"Evaluation failed: {type(error).__name__}: {error}\n")
        else:
            (folder/"evaluation.json").write_text(json.dumps(report, indent=2)+"\n")
    verdict, parked_in_bay, contact_free = score(goal, outcome["status"], report,
                                                 outcome["scenario"] == EXPLORATION)
    outcome.update(expected=goal, verdict=verdict, parked_in_bay=parked_in_bay, contact_free=contact_free)
    (folder/"outcome.json").write_text(json.dumps(outcome, indent=2)+"\n")
    return outcome


def write_summary(batch, outcomes):
    (batch/"summary.json").write_text(json.dumps(outcomes, indent=2)+"\n")
    with (batch/"summary.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=SUMMARY_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows({"run": index, **row} for index, row in enumerate(outcomes, 1))


def run_batch(scenarios, rounds, timeout, output, launcher=LAUNCHER, goals=None):
    """Run every scenario `rounds` times; return (batch folder, outcomes, stop signal name or None)."""
    goals = goals or expected_outcomes()
    output.mkdir(parents=True, exist_ok=True)
    batch = Path(tempfile.mkdtemp(prefix="batch-", dir=output.resolve()))
    say(f"Batch results: {batch}")
    version = git_version(launcher.parent)
    outcomes = []
    with handle_stop_signals(StopRequest()) as request:
        for index, scenario in enumerate(chain.from_iterable(repeat(scenarios, rounds)), 1):
            folder = batch/f"{index:02}-{scenario}"
            outcome = run_case(launcher, folder, scenario, timeout, version, request)
            outcomes.append(evaluate_case(folder, outcome, goals[scenario]))
            write_summary(batch, outcomes)
            say(f"{scenario}: {outcome['status']}, {outcome['verdict']} ({outcome['reason']})")
            if request.signum is not None:
                break
    return batch, outcomes, request.name


def build_parser(goals):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scenarios", nargs="+", choices=list(goals), default=[EXPLORATION, "S1"],
                        metavar="SCENARIO", help=f"cases to run, in order: {', '.join(goals)}")
    parser.add_argument("--repeat", type=int, default=1, help="number of rounds through the scenario list")
    parser.add_argument("--timeout", type=int, default=900, help="wall-clock seconds allowed per run")
    parser.add_argument("--output", type=Path, default=PROJECT_ROOT/"results"/"batch",
                        help="folder that receives one batch-* folder per call")
    return parser


def main(argv=None):
    goals = expected_outcomes()
    parser = build_parser(goals)
    args = parser.parse_args(argv)
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    batch, outcomes, stopped = run_batch(args.scenarios, args.repeat, args.timeout, args.output,
                                         LAUNCHER, goals)
    passed = sum(row["verdict"] == "pass" for row in outcomes)
    say(f"{passed}/{len(outcomes)} runs passed. Summary: {batch/'summary.csv'}")
    if stopped:
        return 130
    return int(passed != len(outcomes))
