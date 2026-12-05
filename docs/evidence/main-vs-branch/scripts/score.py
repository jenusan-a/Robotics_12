"""Score the paired main-vs-mine runs with ONE evaluator and summarise per scenario.

Usage (inside the toolbox, from the branch worktree's parking_lot_sim):
    python3 -B score.py <runs dir> <evaluator tree> <out json>
"""
import glob, json, math, subprocess, sys
from collections import defaultdict
from pathlib import Path

runs_dir, tree, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
scenarios = json.loads((tree/"config/parking_scenarios.json").read_text())
expected = {c["id"]: c["expected"] for c in scenarios["cases"]}

rows = []
for folder in sorted(runs_dir.iterdir()):
    run = next(iter(glob.glob(str(folder/"2026*"))), None)
    if not folder.is_dir() or run is None:
        continue
    version, scenario, rep = folder.name.split("_", 2)
    run = Path(run)
    result = json.loads((run/"result.json").read_text()) if (run/"result.json").exists() else {"status": "no_result"}
    events = [json.loads(l) for l in open(run/"decisions.jsonl")] if (run/"decisions.jsonl").exists() else []
    ev = subprocess.run([sys.executable, "-B", "scripts/evaluate_run.py", str(run)], cwd=tree,
                        capture_output=True, text=True)
    try:
        report = json.loads(ev.stdout)
    except json.JSONDecodeError:
        report = {"evaluator_error": (ev.stderr or ev.stdout)[-300:]}
    reasons = [e.get("reason") for e in events if e["event"] == "execution_interrupted"]
    rows.append({
        "version": version, "scenario": scenario, "rep": rep,
        "status": result.get("status"), "reason": result.get("reason"),
        "sim_s": result.get("sim_s"),
        "zones": report.get("matched_reference_zones"),
        "pos_err_m": report.get("world_position_error_m"),
        "heading_err_deg": report.get("world_heading_error_deg"),
        "min_clearance_m": report.get("sampled_static_clearance_m"),
        "limiting": report.get("limiting_static_object"),
        "contact": report.get("reported_chassis_contact"),
        "final_check_rejections": reasons.count("target_no_longer_qualifies_as_parking_bay"),
        "tracking_errors": reasons.count("tracking_error"),
        "interruptions": len(reasons),
        "parking_attempts": sum(e["event"] == "comparison" and e.get("swept_path") == "accepted" for e in events),
        "evaluator_error": report.get("evaluator_error"),
    })
out.write_text(json.dumps({"expected": expected, "runs": rows}, indent=1))
print(f"{len(rows)} runs scored -> {out}")
