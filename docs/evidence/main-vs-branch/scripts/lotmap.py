import json, math, csv, glob, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, FancyArrowPatch
root = sys.argv[1]; out = sys.argv[2]; runs = sys.argv[3]
g = json.load(open(f"{root}/config/scene_ground_truth.json"))
sc = json.load(open(f"{root}/config/parking_scenarios.json"))
fig, ax = plt.subplots(figsize=(12, 10), dpi=110)
W, H = g["asphalt_size_m"]
ax.add_patch(Rectangle((-W/2, -H/2), W, H, color="#d9dadd", zorder=0))
def box(cx, cy, L, Wd, yaw, **kw):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(cx + dx*c - dy*s, cy + dx*s + dy*c) for dx, dy in ((L/2, Wd/2), (-L/2, Wd/2), (-L/2, -Wd/2), (L/2, -Wd/2))]
    ax.add_patch(Polygon(pts, closed=True, **kw))
for b in g["bays"]:
    car = b.get("car")
    if b["occupied"] and car:
        L, Wd = car["body_size_m"][:2]
        box(*car["position_m"][:2], L, Wd, car["yaw_rad"], fc="#5b5f66", ec="#2b2d31", lw=.6, zorder=2)
for c in sc["cases"]:
    x0, y0, x1, y1 = c["target_zone_xyxy_m"]
    ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, fc="#2e9e5b" if c["expected"] != "REJECT" else "#c0392b", alpha=.25, ec="none", zorder=1))
    ax.text((x0+x1)/2, (y1 + 0.6) if y0 > 0 else (y0 - 1.2), c["id"], ha="center", fontsize=12, weight="bold", zorder=5)
# aisles labels
ax.text(-21, 9.3, "north aisle", fontsize=11, color="#333")
ax.text(-21, -9.2, "south aisle", fontsize=11, color="#333")
ax.add_patch(Rectangle((16.8, -6.5), 7.0, 13, fc="none", ec="#ff4f00", lw=2.5, ls="--", zorder=3))
ax.text(20.3, 7.2, "east\ncross-aisle", ha="center", fontsize=11, color="#ff4f00", weight="bold")
ax.add_patch(Rectangle((-23.8, -6.5), 7.0, 13, fc="none", ec="#888", lw=1.5, ls="--", zorder=3))
ax.text(-20.3, 7.2, "west\ncross-aisle", ha="center", fontsize=11, color="#666")
ax.text(0, 0, "centre rows B and C", ha="center", va="center", fontsize=11, color="white", weight="bold", zorder=6,
        bbox=dict(fc="#5b5f66", ec="none", alpha=.9))
# the two runs: path + final footprint
cols = {"mine_S3_1": "#ff4f00", "mine_S4_1": "#d4006a"}
for name, col in cols.items():
    d = glob.glob(f"{runs}/{name}/2026*")[0]
    rows = list(csv.DictReader(open(f"{d}/run.csv")))
    pts = [(float(r["world_rear_x"]), float(r["world_rear_y"]), float(r["world_heading"])) for r in rows if r["world_rear_x"]]
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=1.6, alpha=.8, zorder=4, label=f"{name.replace('mine_','branch ').replace('_',' run ')} path")
    x, y, yaw = pts[-1]
    cx, cy = x + 0.91*math.cos(yaw), y + 0.91*math.sin(yaw)
    box(cx, cy, 3.0, 2.12, yaw, fc=col, ec="black", lw=1.2, alpha=.85, zorder=6)
ax.annotate("branch parked here twice\n(S3 run 1, S4 run 1)", xy=(19.0, -4.0), xytext=(9, -1.0) , fontsize=12, weight="bold",
            arrowprops=dict(arrowstyle="->", lw=1.8), zorder=7, bbox=dict(fc="white", ec="#ff4f00"))
ax.set_xlim(-W/2, W/2); ax.set_ylim(-H/2, H/2); ax.set_aspect("equal")
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title("Parking lot from above: green = reference accept bay, red = reference reject bay", fontsize=13)
ax.legend(loc="lower right", fontsize=10)
fig.tight_layout(); fig.savefig(out)
