"""One world per test case, built with Jen's generator into worlds/cases/<case>/ (git-ignored).

Run: python3 scripts/generate_case_worlds.py [s1 ... s6]   (all cases if none given)
Start one: bash run_sim.sh world:=worlds/cases/s3/worlds/parking_lot.sdf case:=s3
"""
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.wp1_simulation.generate_lot import generate

OUT = ROOT/"worlds/cases"


def build(case_id):
    """Lot design with only this case; other bays get ordinary parked cars. Returns the case root."""
    design = json.loads((ROOT/"config/lot_design.json").read_text())
    design["cases"] = [c for c in design["cases"] if c["id"].lower() == case_id.lower()]
    if not design["cases"]:
        raise SystemExit(f"unknown case {case_id}")
    root = OUT/case_id.lower()
    shutil.rmtree(root, ignore_errors=True)
    (root/"config").mkdir(parents=True)
    (root/"worlds").mkdir()
    (root/"models").symlink_to(ROOT/"models")
    shutil.copy(ROOT/"config/limo.json", root/"config")
    (root/"config/lot_design.json").write_text(json.dumps(design, indent=2))
    generate(root)
    return root


if __name__ == "__main__":
    for case in sys.argv[1:] or ["s1", "s2", "s3", "s4", "s5", "s6"]:
        print(build(case).relative_to(ROOT))
