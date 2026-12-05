"""Run v0.7.4 parking missions sequentially and retain each attempt's evidence."""

import argparse
from itertools import chain, repeat
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import time

PROJECT = Path(__file__).resolve().parents[1]
SCENARIOS = ("overview", "S1", "S2", "S3", "S4", "S5", "S6")


def git_version(project):
    version = {"git_commit": None, "git_tracked_changes": None}

    def git(*args):
        return subprocess.run(["git", *args], cwd=project, capture_output=True,
                              text=True, check=True).stdout.strip()

    try:
        git("ls-files", "--error-unmatch", "--", "run_autonomous.sh")
        version["git_commit"] = git("rev-parse", "--verify", "HEAD")
        version["git_tracked_changes"] = bool(git("status", "--porcelain", "-uno"))
    except (OSError, subprocess.CalledProcessError):
        pass
    return version


def stop_group(process):
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                process.poll()
                os.killpg(process.pid, 0)
                time.sleep(0.1)
        except ProcessLookupError:
            break
    process.wait()


def mission_outcome(path):
    result = json.loads(path.read_text())
    status, reason = result["status"], result["reason"]
    if status == "failed" and reason == "mission_timeout":
        status = "timeout"
    return status, reason


def run_case(project, folder, scenario, timeout, version=None):
    folder.mkdir()
    root = folder / "mission"
    command = ["bash", str(project / "run_autonomous.sh"), "gui:=false", "rviz:=false",
               f"scenario:={scenario}", f"output_root:={root}"]
    (folder / "command.txt").write_text(shlex.join(command) + "\n")
    start = time.monotonic()
    process = None
    try:
        with (folder / "launch.log").open("w") as log:
            process = subprocess.Popen(command, cwd=project, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            while True:
                exited = process.poll() is not None
                result = next(root.glob("*/result.json"), None)
                if result:
                    status, reason = mission_outcome(result)
                    break
                if exited:
                    status, reason = "launch_error", f"launcher exited {process.returncode} without result.json"
                    break
                remaining = timeout - (time.monotonic() - start)
                if remaining <= 0:
                    status, reason = "timeout", "batch wall-clock limit reached"
                    break
                time.sleep(min(0.25, remaining))
    except KeyboardInterrupt:
        status, reason = "interrupted", "batch stopped by operator"
    except (OSError, ValueError, KeyError, TypeError) as error:
        status, reason = "error", str(error)
    finally:
        outcome_wall_s = round(time.monotonic() - start, 3)
        if process is not None:
            stop_group(process)
    outcome = dict(scenario=scenario, status=status, reason=reason, timeout_s=timeout,
                   elapsed_wall_s=round(time.monotonic() - start, 3), directory=folder.name,
                   outcome_wall_s=outcome_wall_s)
    outcome.update(version if version is not None else git_version(project))
    (folder / "outcome.json").write_text(json.dumps(outcome, indent=2) + "\n")
    return outcome


def save_evaluation(project, folder):
    result = next((folder / "mission").glob("*/result.json"), None)
    if result is None:
        (folder / "evaluation.log").write_text("Evaluation skipped: no mission result.json\n")
        return

    command = [sys.executable, str(project / "scripts" / "evaluate_run.py"), str(result.parent)]
    with (folder / "evaluation.log").open("w") as log:
        try:
            evaluation = subprocess.run(command, cwd=project, stdout=subprocess.PIPE, stderr=log, check=True)
        except (OSError, subprocess.CalledProcessError) as error:
            print(f"Evaluation failed: {error}", file=log)
            return
    (folder / "evaluation.json").write_bytes(evaluation.stdout)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=["overview", "S1"])
    parser.add_argument("--repeat", type=int, default=1, help="number of rounds through the scenario list")
    parser.add_argument("--timeout", type=int, default=900, help="wall-clock seconds per scenario")
    parser.add_argument("--evaluate", action="store_true", help="save independent metrics for each recording")
    parser.add_argument("--output", type=Path, default=PROJECT / "results" / "batch")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    batch = Path(tempfile.mkdtemp(prefix="batch-", dir=args.output.resolve()))
    print(f"Batch results: {batch}", flush=True)
    version = git_version(PROJECT)
    outcomes = []
    scenarios = chain.from_iterable(repeat(args.scenarios, args.repeat))
    for index, scenario in enumerate(scenarios, 1):
        folder = batch / f"{index:02}-{scenario}"
        outcome = run_case(PROJECT, folder, scenario, args.timeout, version)
        outcomes.append(outcome)
        (batch / "summary.json").write_text(json.dumps(outcomes, indent=2) + "\n")
        print(f"{scenario}: {outcome['status']} ({outcome['reason']})", flush=True)
        if outcome["status"] == "interrupted":
            return 130
        if args.evaluate:
            try:
                save_evaluation(PROJECT, folder)
            except KeyboardInterrupt:
                return 130
    return int(any(row["status"] != "parked" for row in outcomes))


if __name__ == "__main__":
    sys.exit(main())
