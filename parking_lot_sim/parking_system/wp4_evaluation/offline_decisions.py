"""Paired static parking decisions on synthetic occupancy grids, without ROS or Gazebo.

Each trial rasterises one scene, perturbs the goal pose and obstacle cells, and asks
every decision method the same question at each clearance margin. The decision
methods, grid type and pose type are passed in (integration/offline_decisions.py),
so this module depends only on the scenes and their reference labels.
"""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

import numpy as np

from .offline_scenes import load_scenes
from .reference_labels import world_boxes

# Uniform bounds per noise level: goal position (m), goal yaw (deg), obstacle shift (cells).
LEVELS = {"zero": (0, 0, 0), "low": (0.06, 1, 1), "high": (0.18, 3, 2)}
MARGINS = (0.10, 0.20)


class CaseGrid:
    """Collision geometry rasterised at cell centres; every cell is observed."""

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
        """Shift each obstacle's cells as one block, so noise moves edges without opening holes."""
        odds = np.full(self.shape, -16, dtype=np.int8)
        for cells in self.objects:
            shift = rng.integers(-edge_cells, edge_cells + 1, size=2) if edge_cells else 0
            x, y = (cells + shift - self.origin).T
            odds[y, x] = 16
        return self.snapshot(self.resolution, tuple(self.origin), odds, self.seen)


def trials(scenes, worlds, cars, labels, robot, settings, *, footprint, pose, snapshot,
           methods, count, seed):
    """One row per (scene, noise, trial, margin, method); methods share each trial's grid and pose."""
    offset = (footprint.front + footprint.back) / 2  # footprint centre ahead of the rear axle
    for case_id, case in scenes.items():
        model = CaseGrid(world_boxes(worlds[case_id].find("world"), cars),
                         settings["grid_resolution_m"], snapshot)
        x, y, heading = case["goal_pose_m_deg"]
        yaw = math.radians(heading)
        truth = labels["cases"][case_id]
        feasible = truth["label"] == "FEASIBLE"
        scored = truth["conclusive"]
        for level, (xy, degrees, edge) in LEVELS.items():
            for index in range(count if level != "zero" else 1):
                rng = np.random.default_rng(np.random.SeedSequence(
                    [seed, int(case_id[0] == "B"), int(case_id[1:]),
                     tuple(LEVELS).index(level), index]))
                dx, dy = rng.uniform(-xy, xy, size=2)
                dh = rng.uniform(-degrees, degrees)
                noisy_yaw = yaw + math.radians(dh)
                grid = model.render(rng, edge)
                goal = pose(x + dx - offset*math.cos(noisy_yaw),
                            y + dy - offset*math.sin(noisy_yaw), noisy_yaw)
                for margin in MARGINS:
                    for name, decide in methods.items():
                        accepted = bool(decide(grid, goal, footprint, margin))
                        yield dict(scene=case_id, noise=level, trial=index, seed=seed,
                                   goal_dx_m=round(dx, 7), goal_dy_m=round(dy, 7),
                                   goal_dyaw_deg=round(dh, 7), max_edge_shift_cells=edge,
                                   margin_m=margin, method=name, label=truth["label"],
                                   conclusive=int(scored), accepted=int(accepted),
                                   unsafe_acceptance=int(accepted and not feasible) if scored else "",
                                   unnecessary_rejection=int(not accepted and feasible) if scored else "")


def tally(rows):
    """(scene or ALL, noise, method, margin) -> [unsafe, infeasible, rejected, feasible] over conclusive rows."""
    counts = defaultdict(lambda: [0, 0, 0, 0])
    for row in rows:
        if not row["conclusive"]:
            continue
        for scene in (row["scene"], "ALL"):
            c = counts[scene, row["noise"], row["method"], row["margin_m"]]
            c[0] += row["unsafe_acceptance"]
            c[1] += row["label"] == "INFEASIBLE"
            c[2] += row["unnecessary_rejection"]
            c[3] += row["label"] == "FEASIBLE"
    return counts


def write_results(out, rows, labels):
    out.mkdir(parents=True, exist_ok=True)
    with (out / "results.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (out / "reference_labels.json").write_text(json.dumps(labels, indent=2) + "\n")
    counts = tally(rows)
    summary = ["# Offline parking decisions", "",
               "Paired synthetic map trials, not Gazebo runs or SLAM output. "
               "S6 is scored for static geometry only; pedestrians are excluded. "
               "Both margins are scored against the same 0.10 m reference labels. "
               "Zero noise is one deterministic trial per scene.", "",
               "| Scene | Noise | Method | Margin (m) | Unsafe / infeasible | Rejected / feasible |",
               "|---|---|---|---:|---:|---:|"]
    for (scene, level, method, margin), (unsafe, invalid, reject, valid) in counts.items():
        summary.append(f"| {scene} | {level} | {method} | {margin:.2f} | "
                       f"{f'{unsafe}/{invalid}' if invalid else 'n/a'} | "
                       f"{f'{reject}/{valid}' if valid else 'n/a'} |")
    (out / "summary.md").write_text("\n".join(summary) + "\n")
    plot(out, counts)
    return counts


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


def main(code, argv=None):
    """code: footprint(robot), pose(x, y, yaw), snapshot class and methods(settings) -> {name: decide}."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path("results/offline_decisions"))
    parser.add_argument("--trials", type=int, default=30, help="Trials per nonzero noise level")
    parser.add_argument("--seed", type=int, default=12074)
    args = parser.parse_args(argv)
    if args.trials < 1 or args.seed < 0:
        parser.error("--trials must be positive and --seed nonnegative")
    data = load_scenes()
    robot, settings = data[4], data[5]
    rows = list(trials(*data, footprint=code.footprint(robot), pose=code.pose,
                       snapshot=code.snapshot, methods=code.methods(settings),
                       count=args.trials, seed=args.seed))
    write_results(args.out, rows, data[3])
    print(f"{len(rows)} decision rows -> {args.out}")
