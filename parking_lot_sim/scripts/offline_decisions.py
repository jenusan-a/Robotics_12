#!/usr/bin/env python3
"""Paired static parking decisions on synthetic maps, without ROS or Gazebo."""
import argparse
from collections import defaultdict
import csv
from functools import partial
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

from offline_geometry import load_scenes, PREFIX
from reference_labels import ROOT, open_source, world_boxes

# xy and yaw are uniform error bounds; edge errors translate each obstacle's
# raster coherently (independent x/y cell offsets, not independent pixel flips).
LEVELS = {"zero": (0, 0, 0), "low": (0.06, 1, 1), "high": (0.18, 3, 2)}
MARGINS = (0.10, 0.20)


def final_only(grid, pose, footprint, margin):
    occupied, observed = grid.area(pose, footprint.bounds(margin, parked=True))
    return not occupied and observed >= 0.94


def full_path(grid, pose, footprint, margin, *, reverse_entries, radius):
    return final_only(grid, pose, footprint, margin) and (
        next(reverse_entries(grid, pose, footprint, radius, margin), None) is not None
    )


class CaseGrid:
    """Pre-rasterise collision geometry at cell centres; every cell is observed."""
    def __init__(self, objects, resolution, snapshot):
        self.resolution = resolution
        self.snapshot = snapshot
        self.objects = []
        for boxes in objects.values():
            cells = []
            for box in boxes:
                corners = box.corners()
                low = np.floor(np.min(corners, axis=0) / resolution).astype(int)
                high = np.floor(np.max(corners, axis=0) / resolution).astype(int)
                xx, yy = np.meshgrid(np.arange(low[0], high[0] + 1),
                                     np.arange(low[1], high[1] + 1))
                dx = (xx + 0.5) * resolution - box.x
                dy = (yy + 0.5) * resolution - box.y
                c, s = math.cos(box.yaw), math.sin(box.yaw)
                inside = ((np.abs(c*dx + s*dy) <= box.a + 1e-9)
                          & (np.abs(-s*dx + c*dy) <= box.b + 1e-9))
                cells.append(np.column_stack((xx[inside], yy[inside])))
            if cells and len(pixels := np.concatenate(cells)):
                self.objects.append(pixels)
        extent = np.concatenate(self.objects)
        padding = math.ceil(5 / resolution)
        self.origin = extent.min(axis=0) - padding
        self.shape = tuple((extent.max(axis=0) - self.origin + padding + 1)[::-1])
        self.seen = np.ones(self.shape, dtype=bool)

    def render(self, rng, edge_cells):
        odds = np.full(self.shape, -16, dtype=np.int8)
        for cells in self.objects:
            shift = rng.integers(-edge_cells, edge_cells + 1, size=2) if edge_cells else 0
            x, y = (cells + shift - self.origin).T
            odds[y, x] = 16
        return self.snapshot(self.resolution, tuple(self.origin), odds, self.seen)


def release_core(archive, directory):
    # Extract only the required modules, never the older checkout's copies.
    # This is a command-line process; loaded release modules live until exit.
    for module in ("parking_core", "patrol_route"):
        (Path(directory) / f"{module}.py").write_bytes(
            archive.read(f"{PREFIX}scripts/{module}.py"))
    sys.path.insert(0, directory)
    try:
        if {"parking_core", "patrol_route"} & sys.modules.keys():
            raise RuntimeError("Release modules already imported; start a fresh process")
        import parking_core
        from patrol_route import Point
        return parking_core, Point
    finally:
        sys.path.remove(directory)


def trials(scenes, worlds, cars, labels, robot, settings, core, Point, count, seed,
           methods=None):
    """Each method sees the same grid and pose at both margins in every trial."""
    methods = methods if methods is not None else {
        "final_only": final_only,
        "full_path": partial(full_path, reverse_entries=core.reverse_entries,
                             radius=settings["planning_radius_m"]),
    }
    footprint = core.Footprint.from_robot(robot)
    offset = (footprint.front + footprint.back) / 2  # true centre to rear axle
    for case_id, case in scenes.items():
        model = CaseGrid(world_boxes(worlds[case_id].find("world"), cars),
                         settings["grid_resolution_m"], core.OccupancySnapshot)
        x, y, heading = case["goal_pose_m_deg"]
        yaw = math.radians(heading)
        truth = labels["cases"][case_id]
        for level, (xy, degrees, edge) in LEVELS.items():
            for index in range(count if level != "zero" else 1):
                rng = np.random.default_rng(np.random.SeedSequence(
                    [seed, int(case_id[0] == "B"), int(case_id[1:]),
                     tuple(LEVELS).index(level), index]))
                dx, dy = rng.uniform(-xy, xy, size=2)
                dh = rng.uniform(-degrees, degrees)
                noisy_yaw = yaw + math.radians(dh)
                grid = model.render(rng, edge)
                pose = Point(x+dx-offset*math.cos(noisy_yaw),
                             y+dy-offset*math.sin(noisy_yaw), noisy_yaw, 0)
                for margin in MARGINS:
                    for name, decide in methods.items():
                        accepted = bool(decide(grid, pose, footprint, margin))
                        feasible = truth["label"] == "FEASIBLE"
                        scored = truth["conclusive"]
                        yield dict(scene=case_id, noise=level, trial=index, seed=seed,
                                   goal_dx_m=round(dx, 7), goal_dy_m=round(dy, 7),
                                   goal_dyaw_deg=round(dh, 7), max_edge_shift_cells=edge,
                                   margin_m=margin, method=name, label=truth["label"],
                                   conclusive=int(scored), accepted=int(accepted),
                                   unsafe_acceptance=int(accepted and not feasible) if scored else "",
                                   unnecessary_rejection=int(not accepted and feasible) if scored else "")


def write_results(out, rows, labels, source_line):
    out.mkdir(parents=True, exist_ok=True)
    with (out / "results.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (out / "reference_labels.json").write_text(json.dumps(labels, indent=2) + "\n")
    counts = defaultdict(lambda: [0, 0, 0, 0])
    for row in rows:
        if not row["conclusive"]:
            continue
        for scene in (row["scene"], "ALL"):
            key = (scene, row["noise"], row["method"], row["margin_m"])
            c = counts[key]
            c[0] += row["unsafe_acceptance"]
            c[1] += row["label"] == "INFEASIBLE"
            c[2] += row["unnecessary_rejection"]
            c[3] += row["label"] == "FEASIBLE"
    summary = ["# v0.7.4 static decision harness", "",
               source_line, "",
               "These are paired synthetic map trials, not Gazebo runs or SLAM output. "
               "S6 is scored for static geometry only; pedestrians are excluded. "
               "All margins are scored against the same 0.10 m independent reference labels. "
               "Zero noise is one deterministic trial per scene.", "",
               "| Scene | Noise | Method | Margin (m) | Unsafe / infeasible | Rejected / feasible |",
               "|---|---|---|---:|---:|---:|"]
    for key, (unsafe, invalid, reject, valid) in counts.items():
        scene, level, method, margin = key
        summary.append(f"| {scene} | {level} | {method} | {margin:.2f} | "
                       f"{f'{unsafe}/{invalid}' if invalid else 'n/a'} | "
                       f"{f'{reject}/{valid}' if valid else 'n/a'} |")
    (out / "summary.md").write_text("\n".join(summary) + "\n")
    plot(out, counts)


def plot(out, counts):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(LEVELS), figsize=(11, 4), sharex=True, sharey=True)
    profiles = sorted({(method, margin) for scene, _, method, margin in counts if scene == "ALL"})
    for ax, level in zip(axes, LEVELS):
        ax.set_title(level.capitalize() + " noise")
        for i, (name, margin) in enumerate(profiles):
            unsafe, invalid, rejected, valid = counts["ALL", level, name, margin]
            ax.scatter(100*unsafe/invalid, 100*rejected/valid,
                       marker=("o", "s", "^", "D")[i % 4], s=95-12*(i % 4),
                       facecolors="none", linewidths=1.5, edgecolors=f"C{i}",
                       label=f"{name}, {margin:.2f} m")
        ax.set(xlim=(-4, 104), ylim=(-4, 104), xlabel="Unsafe acceptances (%)")
        ax.grid(alpha=0.25)
    axes[0].set_ylabel("Unnecessary rejections (%)")
    handles, names = axes[0].get_legend_handles_labels()
    fig.legend(handles, names, loc="lower center", ncol=2, frameon=False)
    fig.tight_layout(rect=(0, 0.14, 1, 1))
    fig.savefig(out / "tradeoff.png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--root", type=Path, default=ROOT, help="Expanded parking_lot_sim directory")
    source.add_argument("--release", type=Path, help="Original v0.7.4 release ZIP")
    parser.add_argument("--out", type=Path, default=Path("offline_results"))
    parser.add_argument("--trials", type=int, default=30, help="Trials per nonzero noise level")
    parser.add_argument("--seed", type=int, default=12074)
    args = parser.parse_args()
    if args.trials < 1 or args.seed < 0:
        parser.error("--trials must be positive and --seed nonnegative")
    with TemporaryDirectory() as directory, open_source(root=args.root, release=args.release) as archive:
        core, Point = release_core(archive, directory)
        data = load_scenes(archive)
        rows = list(trials(*data, core, Point, count=args.trials, seed=args.seed))
    source_line = "Source: expanded `parking_lot_sim` checkout."
    if args.release is not None:
        with args.release.open("rb") as stream:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        source_line = f"Release ZIP SHA-256: `{digest}`."
    write_results(args.out, rows, data[3], source_line)
    print(f"{len(rows)} decision rows -> {args.out}")


if __name__ == "__main__":
    main()
