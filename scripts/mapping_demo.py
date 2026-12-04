"""Mapping with known poses: drive past S2 on Jen's synthetic lot, rebuild the map, compare.

Run: python3 scripts/mapping_demo.py
The reference map, scene geometry and S2 location are used here only, never by the mapper.
"""
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"tests")]
from parking_system.common.geometry import compose
from parking_system.common.obstacle_map import FREE, OCCUPIED, ObstacleMap
from parking_system.wp5_mapping.log_odds import LogOddsMapper
import lidar_sim
from synthetic_lot import lot_map

TRUTH = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
S2 = next(s for s in TRUTH["scenarios"] if s["id"] == "S2")
AISLE_Y = S2["spawn_rear_axle"][1]
DRIVE_X = np.arange(-8.0, 8.0 + 1e-9, 0.1)     # 1 m/s at the lidar's 10 Hz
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
    return mapper, poses, s, mount, height


def reference():
    data, w, h, res, origin = lot_map()
    return ObstacleMap(data, w, h, res, origin)


def near(mask):
    """True where mask is True within one cell (3x3 neighbourhood)."""
    p = np.pad(mask, 1)
    return np.any([p[1 + dj:p.shape[0] - 1 + dj, 1 + di:p.shape[1] - 1 + di]
                   for dj in (-1, 0, 1) for di in (-1, 0, 1)], axis=0)


def window(grid, x0, x1, y0, y1):
    ys, xs = np.mgrid[0:grid.data.shape[0], 0:grid.data.shape[1]]
    px = grid.origin[0] + (xs + 0.5)*grid.resolution
    py = grid.origin[1] + (ys + 0.5)*grid.resolution
    return (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)


def compare(rec, ref):
    assert rec.data.shape == ref.data.shape and rec.resolution == ref.resolution
    assert np.allclose(rec.origin, ref.origin)
    r, g = rec.data, ref.data
    r_obs, g_obs = r >= 0, g >= 0
    r_occ, r_free = r >= OCCUPIED, r_obs & (r <= FREE)
    g_occ, g_free = g >= OCCUPIED, g_obs & (g <= FREE)
    both = r_obs & g_obs
    out = {
        "cells_in_both": int(both.sum()),
        "occupied_cells": int((r_occ & both).sum()),
        "occupied_errors": int((r_occ & both & ~near(g_occ)).sum()),
        "free_cells": int((r_free & both).sum()),
        "free_errors": int((r_free & both & g_occ & ~near(g_free)).sum()),
        "uncertain_cells": int((both & ~r_occ & ~r_free).sum()),
        "reference_obstacle_cells_seen": int((g_occ & r_obs).sum()),
        "missed_obstacle_cells": int((g_occ & r_obs & ~near(r_occ)).sum()),
        "coverage_whole_lot": round(float((r_obs & g_obs).sum()/g_obs.sum()), 3),
    }
    # Errors on case obstacles lower than the lidar plane, which the main lidar cannot see.
    low = np.zeros_like(both)
    for o in TRUTH["obstacles"]:
        if o["size_m"][2] <= lidar_sim.mount()[1]:
            (cx, cy), (lx, ly) = o["centre_m"], o["size_m"][:2]
            low |= window(ref, cx - lx/2 - 0.1, cx + lx/2 + 0.1, cy - ly/2 - 0.1, cy + ly/2 + 0.1)
    out["free_errors_on_low_obstacles"] = int((r_free & both & g_occ & ~near(g_free) & low).sum())
    out["missed_on_low_obstacles"] = int((g_occ & r_obs & ~near(r_occ) & low).sum())
    x, y = S2["center_m"]
    s2 = window(ref, x - 5, x + 5, y - 2.5, AISLE_Y)
    out["coverage_s2_area"] = round(float((r_obs & g_obs & s2).sum()/(g_obs & s2).sum()), 3)
    return out


def picture(rec, ref, poses, path=PICTURE, bays=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def image(data):
        rgb = np.full(data.shape + (3,), 0.6)           # uncertain: 26..64
        rgb[(data >= 0) & (data <= FREE)] = 1.0
        rgb[data >= OCCUPIED] = 0.0
        rgb[data < 0] = (0.75, 0.82, 0.9)
        return rgb

    x0, y0 = rec.origin[:2]
    extent = (x0, x0 + rec.data.shape[1]*rec.resolution, y0, y0 + rec.data.shape[0]*rec.resolution)
    fig, axes = plt.subplots(2, 1, figsize=(10, 9), sharex=True)
    for ax, grid, title in ((axes[0], ref, "Jen's lot_map (reference)"),
                            (axes[1], rec, "Reconstructed log-odds map, known poses")):
        ax.imshow(image(grid.data), origin="lower", extent=extent, interpolation="nearest")
        ax.plot([p[0] for p in poses], [p[1] for p in poses], "-", color="tab:orange", lw=1.5, label="rear axle path")
        for label, colour, bay in bays:
            if grid is bay[0]:
                gx, gy, gyaw = bay[1]
                ax.arrow(gx, gy, 1.2*np.cos(gyaw), 1.2*np.sin(gyaw), width=0.12, color=colour)
                ax.text(gx + 0.3, gy - 1.2, label, color=colour, fontsize=8)
        ax.set_xlim(-16, 16)
        ax.set_ylim(-15, 1)
        ax.set_aspect("equal")
        ax.set_title(title)
        ax.set_ylabel("y [m]")
    axes[1].set_xlabel("x [m]")
    axes[0].legend(loc="upper right", fontsize=8)
    fig.text(0.01, 0.005, "white free, black occupied, grey uncertain, blue unknown", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def report(rec, ref, poses, s, mount, height):
    print(f"Lidar: {s['samples']} beams, {s['angle_min']:.4f} rad + i*{s['angle_increment']:.6f}, "
          f"{s['range_min']}-{s['range_max']} m, noise {s['noise_std']} m (seed {SEED}); "
          f"mount x={mount[0]:.3f} m, height {height:.2f} m")
    print(f"Drive: {len(poses)} scans, x {poses[0][0]:.1f} -> {poses[-1][0]:.1f} m at y = {AISLE_Y:.3f} m")
    print("Comparison with lot_map over cells observed in both (one-cell boundary tolerance):")
    for k, v in compare(rec, ref).items():
        print(f"  {k:30s} {v}")


def main():
    mapper, poses, s, mount, height = build_map()
    rec, ref = mapper.to_obstacle_map(), reference()
    report(rec, ref, poses, s, mount, height)
    picture(rec, ref, poses)
    print(f"Picture: {PICTURE.relative_to(ROOT)}")
    return mapper, rec, ref, poses


if __name__ == "__main__":
    main()
