"""Replay a logged run's ground-truth path through simulated lidars; test the row-end candidate with the guard on vs off."""
import csv, glob, json, math, random, sys
from pathlib import Path
sys.path.insert(0, "/home/jenusan/Downloads/IR_Group12_Fallback/handoff/obvious_world")
import offline_bay_check as obc
tree, world, run, t_decide = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
api = obc.load_impl("modular", tree)
P = Path(tree)
settings = json.loads((P/"config/parking.json").read_text()); robot = json.loads((P/"config/limo.json").read_text())
fp = api.Footprint.from_robot(robot); margin = settings["parking_clearance_m"]
rows = [r for r in csv.DictReader(open(glob.glob(run+"/run.csv")[0])) if r["world_rear_x"]]
p0 = rows[0]
origin = (float(p0["world_rear_x"]), float(p0["world_rear_y"]), float(p0["world_heading"]))
m = obc.Mapper(api, obc.parse_world(world), origin, settings["grid_resolution_m"], random.Random(1))
last = -1
for r in rows:
    t = float(r["sim_s"])
    if t > t_decide: break
    if t - last < 0.2: continue
    last = t
    m.scan_at(api.Point(float(r["world_rear_x"]), float(r["world_rear_y"]), float(r["world_heading"]), 0))
ev = [json.loads(l) for l in open(glob.glob(run+"/decisions.jsonl")[0])]
acc = [e for e in ev if e["event"] == "comparison" and e.get("swept_path") == "accepted" and e["sim_s"] <= t_decide + 1][0]
gx, gy, gyaw = acc["goal"]
# map/odom frame of the run starts at the spawn rear axle, as the Mapper's odom frame does
cand = api.Point(gx, gy, gyaw, 0)
w = m.world(cand)
print(f"run {Path(run).parent.name}: accepted candidate at world ({w.x:.2f},{w.y:.2f}) heading {math.degrees(w.yaw):.0f} deg, scans up to {t_decide}s")
lows = [m.layers[t] for t in ("/scan_low_front", "/scan_low_rear")]
for cov in (False, True):
    g = m.layers["/scan"].snapshot(lows, ground_coverage=cov)
    ot = api.open_through(g, cand, fp)
    ss = api.slot_score(g, cand, fp, margin, [])
    print(f"  guard {'ON ' if cov else 'OFF'}: open_through (through-lane?) = {ot}   slot_score = {'accepted' if ss is not None else 'rejected'}")
    if cov:
        for d in (fp.back-2.0, fp.front+2.0):
            pt = api.motion(cand, d, 0); pw = m.world(pt)
            print(f"     ground seen by low lidars at ({pw.x:.1f},{pw.y:.1f})? {g.has_ground_observation(pt)}")
