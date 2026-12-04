"""Drive past S2 on Jen's synthetic lot, rebuild the map, compare with lot_map, run Jen's detector on both.

Reference geometry is used here only, never by the mapper. Run: python3 scripts/detect_on_map.py
"""
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests")]
from parking_system.common.geometry import Vehicle, compose
from parking_system.common.obstacle_map import FREE, OCCUPIED, ObstacleMap
from parking_system.wp2_space_assessment.assessment import assess
from parking_system.wp2_space_assessment.detect import detect
from parking_system.wp5_mapping.log_odds import LogOddsMapper
import lidar_sim
from synthetic_lot import lot_map

TRUTH = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
CFG = json.loads((ROOT/"config/bay_assessment.json").read_text())
S2 = next(s for s in TRUTH["scenarios"] if s["id"] == "S2")
AISLE_Y = S2["spawn_rear_axle"][1]
DRIVE_X = np.arange(-8.0, 8.0 + 1e-9, 0.1)       # 1 m/s at 10 Hz
DETECT_X = -4.0
SWEEP_X = np.arange(-6.0, 0.01, 0.5)
SEED = 0
PICTURE = ROOT/"docs/mapping_s2.png"


def build_map():
    s = lidar_sim.sensor()
    mount, height = lidar_sim.mount()
    obstacles = lidar_sim.visible_boxes(height)
    rng = np.random.default_rng(SEED)
    mapper = LogOddsMapper()
    poses = [(x, AISLE_Y, 0.0) for x in DRIVE_X]
    for pose in poses:
        ranges = lidar_sim.scan(compose(pose, mount), obstacles, s, rng)
        mapper.integrate(pose, ranges, s["angle_min"], s["angle_increment"], s["range_min"], s["range_max"])
    return mapper.to_obstacle_map(), poses, height


def near(mask):
    """True within one cell of a True cell."""
    p = np.pad(mask, 1)
    h, w = mask.shape
    return np.any([p[1 + dj:h + 1 + dj, 1 + di:w + 1 + di] for dj in (-1, 0, 1) for di in (-1, 0, 1)], axis=0)


def window(grid, x0, x1, y0, y1):
    ys, xs = np.mgrid[0:grid.data.shape[0], 0:grid.data.shape[1]]
    px, py = grid.origin[0] + (xs + 0.5)*grid.resolution, grid.origin[1] + (ys + 0.5)*grid.resolution
    return (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)


def compare(rec, ref, lidar_height):
    r, g = rec.data, ref.data
    r_occ, r_free = r >= OCCUPIED, (r >= 0) & (r <= FREE)
    g_occ, g_free = g >= OCCUPIED, (g >= 0) & (g <= FREE)
    both = (r >= 0) & (g >= 0)
    free_err = r_free & both & g_occ & ~near(g_free)
    missed = g_occ & (r >= 0) & ~near(r_occ)
    low = np.zeros_like(both)          # case obstacles below the lidar plane
    for o in TRUTH["obstacles"]:
        if o["size_m"][2] <= lidar_height:
            (cx, cy), (lx, ly) = o["centre_m"], o["size_m"][:2]
            low |= window(ref, cx - lx/2 - 0.1, cx + lx/2 + 0.1, cy - ly/2 - 0.1, cy + ly/2 + 0.1)
    s2 = window(ref, S2["center_m"][0] - 5, S2["center_m"][0] + 5, S2["center_m"][1] - 2.5, AISLE_Y)
    return {"cells_in_both": int(both.sum()),
            "occupied_errors": f"{int((r_occ & both & ~near(g_occ)).sum())} of {int((r_occ & both).sum())}",
            "free_errors": f"{int(free_err.sum())} of {int((r_free & both).sum())} ({int((free_err & low).sum())} on low obstacles)",
            "missed_obstacle_cells": f"{int(missed.sum())} of {int((g_occ & (r >= 0)).sum())} ({int((missed & low).sum())} on low obstacles)",
            "uncertain_cells": int((both & ~r_occ & ~r_free).sum()),
            "coverage_whole_lot": round(float(both.sum()/(g >= 0).sum()), 3),
            "coverage_s2_area": round(float((both & s2).sum()/((g >= 0) & s2).sum()), 3)}


def decide(grid, x, vehicle):
    bays = detect(grid, (x, AISLE_Y, 0.0), 0.0, vehicle, CFG)
    for b in bays:
        assess(grid, b, vehicle, CFG)
    return bays, next((b for b in bays if b.side == -1 and abs(b.mouth[0] - S2["center_m"][0]) < 1.0), None)


def picture(maps, poses, goals):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(10, 9), sharex=True)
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
        ax.set(xlim=(-16, 16), ylim=(-15, 1), aspect="equal", title=title, ylabel="y [m]")
    axes[0].legend(loc="upper right", fontsize=8)
    axes[1].set_xlabel("x [m]  (white free, black occupied, grey uncertain, blue unknown, red arrow S2 goal)")
    fig.tight_layout()
    fig.savefig(PICTURE, dpi=130)
    plt.close(fig)


def main():
    rec, poses, lidar_height = build_map()
    data, w, h, res, origin = lot_map()
    ref = ObstacleMap(data, w, h, res, origin)
    print(f"{len(poses)} scans, x {poses[0][0]:.1f} -> {poses[-1][0]:.1f} m, seed {SEED}. Rebuilt vs lot_map:")
    for k, v in compare(rec, ref, lidar_height).items():
        print(f"  {k:22s} {v}")

    vehicle = Vehicle.load()
    maps = {"Jen's lot_map (ideal)": ref, "Rebuilt log-odds map, known poses": rec}
    print(f"\nS2 from detect() at x = {DETECT_X}:")
    goals = []
    for name, grid in maps.items():
        bays, s2 = decide(grid, DETECT_X, vehicle)
        goals.append(s2.goal if s2 else None)
        print(f"  {name:34s} {len(bays)} bays; S2 " + ("not found" if s2 is None else
              f"{s2.decision.value}, width {s2.width:.2f} m, goal {tuple(round(v, 2) for v in s2.goal or ())}"))
    print("\nS2 decision for other detection poses (ideal | rebuilt):")
    for x in SWEEP_X:
        out = [decide(g, x, vehicle)[1] for g in maps.values()]
        print(f"  x = {x:5.1f}  " + " | ".join("not found" if b is None else b.decision.value for b in out))
    picture(maps, poses, goals)
    print(f"\nPicture: {PICTURE.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
