import csv
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from run_batch import git_version


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


class BatchVersionTests(unittest.TestCase):
    def test_version_and_export_across_repeated_attempts(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            scripts = project / "scripts"
            scripts.mkdir()
            shutil.copy(SCRIPTS / "run_batch.py", scripts)
            launcher = project / "run_autonomous.sh"
            launcher.write_text("exit 2\n")

            def git(*args):
                return subprocess.check_output(["git", *args], cwd=project, text=True).strip()

            self.assertIsNone(git_version(project)["git_commit"])
            git("init", "-q")
            git("add", "run_autonomous.sh", "scripts")
            git("-c", "user.name=Test", "-c", "user.email=test@example.org",
                "commit", "-qm", "fixture")
            expected = git("rev-parse", "HEAD")
            self.assertEqual(git_version(project), {"git_commit": expected, "git_tracked_changes": False})
            launcher.write_text("exit 3\n")
            trial = subprocess.run([sys.executable, scripts / "run_batch.py", "--scenarios",
                                    "overview", "S1", "--repeat", "2"], capture_output=True)
            self.assertEqual(trial.returncode, 1)
            summary, = project.glob("results/batch/*/summary.json")
            outcomes = json.loads(summary.read_text())
            self.assertEqual([r["scenario"] for r in outcomes], ["overview", "S1"] * 2)
            for row in outcomes:
                self.assertEqual(row["git_commit"], expected)
                self.assertIs(row["git_tracked_changes"], True)
                self.assertEqual(row, json.loads((summary.parent / row["directory"] / "outcome.json").read_text()))

            legacy = project / "legacy.json"
            legacy.write_text(json.dumps([{k: v for k, v in outcomes[0].items()
                                          if not k.startswith("git_") and k != "outcome_wall_s"}]))
            output = subprocess.check_output([sys.executable, SCRIPTS / "export_batch_csv.py",
                                              summary, legacy], text=True)
            rows = list(csv.DictReader(io.StringIO(output)))
            self.assertEqual([r["git_commit"] for r in rows], [expected] * 4 + [""])
            self.assertEqual([r["git_tracked_changes"] for r in rows], ["True"] * 4 + [""])
            self.assertEqual([r["outcome_wall_s"] for r in rows],
                             [str(row["outcome_wall_s"]) for row in outcomes] + [""])
