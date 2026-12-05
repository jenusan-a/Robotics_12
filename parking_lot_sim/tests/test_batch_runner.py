import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from run_batch import run_case


class BatchRunnerTests(unittest.TestCase):
    def attempt(self, script, timeout=3):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / "run_autonomous.sh").write_text(script)
            folder = project / "01-S1"
            outcome = run_case(project, folder, "S1", timeout)
            self.assertEqual(outcome, json.loads((folder / "outcome.json").read_text()))
            self.assertIn("gui:=false rviz:=false scenario:=S1", (folder / "command.txt").read_text())
            self.assertTrue((folder / "launch.log").exists())
            return outcome

    def test_completed_mission_stops_running_launcher(self):
        script = """dir="${4#output_root:=}/sample"
mkdir -p "$dir"
echo '{"status":"parked","reason":"standstill"}' > "$dir/result.json"
exec sleep 60
"""
        outcome = self.attempt(script)
        self.assertEqual(outcome["status"], "parked")
        self.assertLess(outcome["outcome_wall_s"], outcome["elapsed_wall_s"])

    def test_launch_error(self):
        self.assertEqual(self.attempt("exit 2")["status"], "launch_error")

    def test_wall_timeout(self):
        self.assertEqual(self.attempt("exec sleep 60", timeout=1)["status"], "timeout")

    def test_batch_saves_evidence_and_continues_after_evaluation_error(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory)
            scripts = project / "scripts"
            scripts.mkdir()
            runner = Path(__file__).resolve().parents[1] / "scripts" / "run_batch.py"
            shutil.copyfile(runner, scripts / runner.name)
            (project / "run_autonomous.sh").write_text("""\
if [ "$3" = scenario:=S3 ]; then exit 2; fi
dir="${4#output_root:=}/sample"
mkdir -p "$dir"
printf '{"status":"parked","reason":"%s"}\n' "$3" > "$dir/result.json"
""")
            (scripts / "evaluate_run.py").write_text("""\
import json
from pathlib import Path
import sys

result = json.loads((Path(sys.argv[1]) / "result.json").read_text())
if result["reason"] == "scenario:=S2":
    sys.exit("No independent poses")
print(json.dumps({"mission_status": result["status"]}))
""")

            trial = subprocess.run([sys.executable, scripts / runner.name, "--evaluate",
                                    "--scenarios", "S2", "S1", "S3"],
                                   capture_output=True, text=True, timeout=15)
            self.assertEqual(trial.returncode, 1, trial.stderr)
            summary, = project.glob("results/batch/*/summary.json")
            self.assertEqual([row["status"] for row in json.loads(summary.read_text())],
                             ["parked", "parked", "launch_error"])
            batch = summary.parent
            self.assertFalse((batch / "01-S2/evaluation.json").exists())
            self.assertIn("No independent poses", (batch / "01-S2/evaluation.log").read_text())
            self.assertEqual(json.loads((batch / "02-S1/evaluation.json").read_text()),
                             {"mission_status": "parked"})
            self.assertIn("no mission result.json", (batch / "03-S3/evaluation.log").read_text())
