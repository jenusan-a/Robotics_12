"""Drive past one test bay in its own world, rebuild the map, compare with lot_map, run Jen's detector on both.

Ground truth is used here only, never by the mapper. Run: python3 scripts/detect_on_map.py [s2 s3 ...] [--save-docs]
Pictures go to results/ (git-ignored); --save-docs writes the report copies in docs/ instead.
"""
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests"), str(ROOT/"scripts")]
from parking_system.common.geometry import Vehicle, compose, to_local
from parking_system.common.obstacle_map import FREE, OCCUPIED, ObstacleMap
from parking_system.wp2_space_assessment.assessment import assess
from parking_system.wp2_space_assessment.detect import detect
from parking_system.wp5_mapping.log_odds import LogOddsMapper
import generate_case_worlds
import lidar_sim
import synthetic_lot

CFG = json.loads((ROOT/"config/bay_assessment.json").read_text())
DRIVE = np.arange(0.0, 16.0 + 1e-9, 0.1)          # metres from the spawn, 1 m/s at 10 Hz
DETECT_AT = 4.0                                    # metres from the spawn
SWEEP = np.arange(2.0, 8.01, 0.5)
SEED = 0


def load_case(case_id):
    synthetic_lot.ROOT = generate_case_worlds.build(case_id)
    truth = json.loads((synthetic_lot.ROOT/"config/scene_ground_truth.json").read_text())
    return truth, truth["scenarios"][0]


def lane(truth, case):
    """Spawn pose, moved to the middle of the free lane beside any aisle obstacle."""
    x, y, yaw = case["spawn_rear_axle"]
    for o in truth["obstacles"]:
        cy, half = o["centre_m"][1], o["size_m"][1]/2
        away = 1 if cy > case["center_m"][1] else -1
        face = cy + away*half
        fronts = [b["car"]["position_m"][1] - away*b["car"]["envelope_m"][0]/2 for b in truth["bays"]
                  if away*(b["car"]["position_m"][1] - cy) > 0]
        y = (face + min(fronts, key=lambda f: abs(f - face)))/2
    return (x, y, yaw)


MAIN, ALL = ("lidar_link",), ("lidar_link", "low_front_link", "low_rear_link")


def build_map(start, frames, drive=DRIVE):
    """All listed lidars scan at each pose along the drive (the low lidars really run at 12 Hz, not 10)."""
    lidars = []
    for frame in frames:
        mount, height = lidar_sim.mount(frame)
        lidars.append((frame, lidar_sim.sensor(frame), mount, lidar_sim.visible_boxes(height)))
    rng = np.random.default_rng(SEED)
    mapper = LogOddsMapper()
    poses = [compose(start, (d, 0.0, 0.0)) for d in drive]
    for pose in poses:
        for frame, s, mount, obstacles in lidars:
            ranges = lidar_sim.scan(compose(pose, mount), obstacles, s, rng)
            mapper.integrate(pose, frame, ranges, s["angle_min"], s["angle_increment"], s["range_min"], s["range_max"])
    return mapper.to_obstacle_map(), poses


def near(mask):
    """True within one cell of a True cell."""
    p = np.pad(mask, 1)
    h, w = mask.shape
    return np.any([p[1 + dj:h + 1 + dj, 1 + di:w + 1 + di] for dj in (-1, 0, 1) for di in (-1, 0, 1)], axis=0)


def window(grid, x0, x1, y0, y1):
    ys, xs = np.mgrid[0:grid.data.shape[0], 0:grid.data.shape[1]]
    px, py = grid.origin[0] + (xs + 0.5)*grid.resolution, grid.origin[1] + (ys + 0.5)*grid.resolution
    return (px >= min(x0, x1)) & (px <= max(x0, x1)) & (py >= min(y0, y1)) & (py <= max(y0, y1))


def compare(rec, ref, truth, case, start):
    r, g = rec.data, ref.data
    r_occ, r_free = r >= OCCUPIED, (r >= 0) & (r <= FREE)
    g_occ, g_free = g >= OCCUPIED, (g >= 0) & (g <= FREE)
    both = (r >= 0) & (g >= 0)
    free_err = r_free & both & g_occ & ~near(g_free)
    missed = g_occ & (r >= 0) & ~near(r_occ)
    low = np.zeros_like(both)          # case obstacles below the main lidar plane
    for o in truth["obstacles"]:
        if o["size_m"][2] <= lidar_sim.mount("lidar_link")[1]:
            (cx, cy), (lx, ly) = o["centre_m"], o["size_m"][:2]
            low |= window(ref, cx - lx/2 - 0.1, cx + lx/2 + 0.1, cy - ly/2 - 0.1, cy + ly/2 + 0.1)
    cx, cy = case["center_m"]
    bay = window(ref, cx - 5, cx + 5, cy + np.sign(cy)*2.5, start[1])
    return {"cells_in_both": int(both.sum()),
            "occupied_errors": f"{int((r_occ & both & ~near(g_occ)).sum())} of {int((r_occ & both).sum())}",
            "free_errors": f"{int(free_err.sum())} of {int((r_free & both).sum())} ({int((free_err & low).sum())} on low obstacles)",
            "missed_obstacle_cells": f"{int(missed.sum())} of {int((g_occ & (r >= 0)).sum())} ({int((missed & low).sum())} on low obstacles)",
            "uncertain_cells": int((both & ~r_occ & ~r_free).sum()),
            "coverage_whole_lot": round(float(both.sum()/(g >= 0).sum()), 3),
            "coverage_bay_area": round(float((both & bay).sum()/((g >= 0) & bay).sum()), 3)}


def decide(grid, pose, case, vehicle):
    """All bays detect() finds from pose, assessed; plus the one at the test case, if found."""
    bays = detect(grid, pose, pose[2], vehicle, CFG)
    for b in bays:
        assess(grid, b, vehicle, CFG)
    along = lambda p: to_local(pose, [p[:2]])[0, 0]
    return bays, next((b for b in bays if abs(along(b.mouth) - along(case["center_m"])) < 1.0), None)


def picture(path, maps, poses, goals, case):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cx, cy = case["center_m"]
    fig, axes = plt.subplots(len(maps), 1, figsize=(10, 4.4*len(maps)), sharex=True)
    for ax, (title, grid), goal in zip(axes, maps.items(), goals):
        rgb = np.full(grid.data.shape + (3,), 0.6)
        rgb[(grid.data >= 0) & (grid.data <= FREE)] = 1.0
        rgb[grid.data >= OCCUPIED] = 0.0
        rgb[grid.data < 0] = (0.75, 0.82, 0.9)
        x0, y0 = grid.origin[:2]
        h, w = grid.data.shape
        ax.imshow(rgb, origin="lower", interpolation="nearest",
                  extent=(x0, x0 + w*grid.resolution, y0, y0 + h*grid.resolution))
        ax.plot([p[0] for p in poses], [p[1] for p in poses], color="tab:orange", label="rear axle path")
        if goal:
            ax.arrow(goal[0], goal[1], 1.2*np.cos(goal[2]), 1.2*np.sin(goal[2]), width=0.12, color="tab:red")
        ax.set(xlim=(cx - 16, cx + 16), ylim=sorted((cy + np.sign(cy)*3.5, cy - np.sign(cy)*12.5)),
               aspect="equal", title=title, ylabel="y [m]")
    axes[0].legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("x [m]  (white free, black occupied, grey uncertain, blue unknown, red arrow goal)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def run_case(case_id, vehicle, out_dir):
    truth, case = load_case(case_id)
    start = lane(truth, case)
    data, w, h, res, origin = synthetic_lot.lot_map()
    maps = {f"Jen's lot_map, {case['id']} world (ideal)": ObstacleMap(data, w, h, res, origin)}
    print(f"\n=== {case['id']} ({case['name']}, expected {case['expected']}) ===")
    print(f"{len(DRIVE)} poses from ({start[0]:.2f}, {start[1]:.2f}), {DRIVE[-1]:.0f} m, seed {SEED}. Rebuilt vs lot_map:")
    for name, frames in (("Rebuilt, main lidar only (before)", MAIN), ("Rebuilt, main + low lidars (after)", ALL)):
        maps[name], poses = build_map(start, frames)
        print(f"  {name}:")
        for k, v in compare(maps[name], next(iter(maps.values())), truth, case, start).items():
            print(f"    {k:22s} {v}")

    pose = compose(start, (DETECT_AT, 0.0, 0.0))
    print(f"{case['id']} from detect() at ({pose[0]:.2f}, {pose[1]:.2f}):")
    goals = []
    for name, grid in maps.items():
        bays, b = decide(grid, pose, case, vehicle)
        goals.append(b.goal if b else None)
        print(f"  {name:42s} {len(bays)} bays; {case['id']} " + ("not found" if b is None else
              f"{b.decision.value}, width {b.width:.2f} m, goal {tuple(round(v, 2) for v in b.goal or ())}"))
    print(f"{case['id']} decision along the drive (ideal | before | after):")
    for d in SWEEP:
        p = compose(start, (d, 0.0, 0.0))
        out = [decide(g, p, case, vehicle)[1] for g in maps.values()]
        print(f"  x = {p[0]:5.1f}  " + " | ".join("not found" if b is None else b.decision.value for b in out))
    path = out_dir/f"mapping_{case_id.lower()}.png"
    picture(path, maps, poses, goals, case)
    print(f"Picture: {path.relative_to(ROOT)}")


if __name__ == "__main__":
    vehicle = Vehicle.load()
    args = sys.argv[1:]
    out_dir = ROOT/("docs" if "--save-docs" in args else "results")
    out_dir.mkdir(exist_ok=True)
    for case_id in [a for a in args if a != "--save-docs"] or ["s2"]:
        run_case(case_id, vehicle, out_dir)
