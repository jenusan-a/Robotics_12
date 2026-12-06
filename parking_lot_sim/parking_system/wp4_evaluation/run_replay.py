"""Replay a recorded parking run offline from run.csv and decisions.jsonl.

Draws where the car went over the map it saved, marks the key moments
(reversing, stops, recoveries, interruptions, rejections and the outcome),
and exports images for the report and slides. Optionally renders a snapshot
at one moment or an animated GIF. The path is drawn in the frame the mission
tracked (mission_x/y/heading, e.g. the SLAM map frame, so it lines up with the
saved map) when run.csv has those columns, and from odometry otherwise. Gazebo
ground truth is only drawn when the run recorded it, and only for comparison;
nothing here feeds back into a run.
"""

import argparse
import bisect
import csv
from dataclasses import dataclass, field
import json
import math
from pathlib import Path

import numpy as np

from .. import PROJECT_ROOT

MOVING_M_S = 0.05
STOPPED_M_S = 0.03
KEY_EVENTS = {
    "executing_parking": "parking manoeuvre",
    "local_recovery": "recovery",
    "execution_interrupted": "interrupted",
    "live_bay_rejected": "bay rejected",
    "inspection": "inspection",
    "parked": "parked",
    "failed": "failed",
}


@dataclass
class Run:
    folder: Path
    samples: list
    events: list
    result: dict
    map_image: object = None
    map_extent: tuple = None
    truth: list = field(default_factory=list)
    frame: str = "odom"

    @property
    def times(self):
        return [s["t"] for s in self.samples]


def _float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def path_frame(path):
    """The frame to draw the path in: the mission frame if run.csv logged a non-odom mission pose, else odom."""
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            if row.get("mission_x") and row.get("mission_y"):
                return row.get("mission_frame") or "mission"
    return "odom"


def read_samples(path, frame="odom"):
    """Samples with the pose in the given frame; rows without a pose in that frame are skipped."""
    pose = ("odom_x", "odom_y", "odom_heading") if frame == "odom" else ("mission_x", "mission_y", "mission_heading")
    samples = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            t, x, y, yaw = (_float(row.get(k)) for k in ("sim_s", *pose))
            if None in (t, x, y, yaw):
                continue
            samples.append({
                "t": t, "x": x, "y": y, "yaw": yaw,
                "v": _float(row.get("odom_v")) or 0.0,
                "phase": row.get("phase", ""), "guard": row.get("guard", ""),
                "world": tuple(_float(row.get(k)) for k in ("world_rear_x", "world_rear_y", "world_heading")),
            })
    return samples


def read_truth(folder, samples):
    """Ground truth from run.csv, or from ground_truth.csv if the run folder contains one."""
    inline = [(s["t"], *s["world"]) for s in samples if None not in s["world"]]
    if inline:
        return inline
    path = folder/"ground_truth.csv"
    if not path.is_file():
        return []
    truth = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            values = [_float(row.get(k)) for k in ("stamp_s", "world_rear_x", "world_rear_y", "world_heading")]
            if None not in values:
                truth.append(tuple(values))
    return sorted(truth)


def read_map(folder):
    image_path, meta_path = folder/"parking_map.pgm", folder/"parking_map.yaml"
    if not (image_path.is_file() and meta_path.is_file()):
        return None, None
    raw = image_path.read_bytes()
    parts = raw.split(b"\n", 3)
    if parts[0].strip() != b"P5" or len(parts) < 4:
        return None, None
    width, height = map(int, parts[1].split())
    image = np.frombuffer(parts[3][:width*height], dtype=np.uint8)
    if image.size != width*height:
        return None, None
    meta = {}
    for line in meta_path.read_text().splitlines():
        key, _, value = line.partition(":")
        meta[key.strip()] = value.strip()
    resolution = float(meta["resolution"])
    ox, oy = (float(v) for v in meta["origin"].strip("[]").split(",")[:2])
    return image.reshape(height, width), (ox, ox+width*resolution, oy, oy+height*resolution)


def load(folder):
    folder = Path(folder)
    frame = path_frame(folder/"run.csv")
    samples = read_samples(folder/"run.csv", frame)
    if not samples:
        raise ValueError(f"{folder/'run.csv'} has no {frame} pose samples")
    events = [json.loads(line) for line in (folder/"decisions.jsonl").read_text().splitlines() if line.strip()]
    result_path = folder/"result.json"
    result = json.loads(result_path.read_text()) if result_path.is_file() else {"status": "unfinished"}
    image, extent = read_map(folder)
    return Run(folder, samples, events, result, image, extent, read_truth(folder, samples), frame)


def direction_segments(samples):
    """Split the run into forward, reverse and stopped stretches using odometry speed."""
    segments = []
    for sample in samples:
        v = sample["v"]
        kind = "forward" if v > MOVING_M_S else "reverse" if v < -MOVING_M_S else "stopped"
        if segments and segments[-1]["kind"] == kind:
            segments[-1]["end"] = sample["t"]
            segments[-1]["points"].append((sample["x"], sample["y"]))
        else:
            if segments:
                segments[-1]["points"].append((sample["x"], sample["y"]))
            segments.append({"kind": kind, "start": sample["t"], "end": sample["t"],
                             "points": [(sample["x"], sample["y"])]})
    return segments


def distance_travelled(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def key_moments(run, min_stop_s=2.0, min_reverse_m=0.3):
    """The moments worth inspecting, in time order."""
    moments = []
    for segment in direction_segments(run.samples):
        duration = segment["end"]-segment["start"]
        if segment["kind"] == "reverse" and distance_travelled(segment["points"]) >= min_reverse_m:
            moments.append({"t": segment["start"], "kind": "reversing",
                            "detail": f"{distance_travelled(segment['points']):.1f} m over {duration:.1f} s"})
        if segment["kind"] == "stopped" and duration >= min_stop_s:
            moments.append({"t": segment["start"], "kind": "stopped",
                            "detail": f"{duration:.1f} s, {sample_at(run, segment['start'])['guard']}"})
    rejected = {}
    for event in run.events:
        name = event.get("event")
        if name == "survey_target_rejected":
            reason = event.get("reason", "")
            rejected[reason] = rejected.get(reason, 0)+1
        if name in KEY_EVENTS:
            detail = describe(event)
            if name == "local_recovery":
                detail = "forward" if event.get("direction", 1) > 0 else "reverse"
            if name == "inspection":
                detail = f"station {event.get('station')}: {detail}"
            moments.append({"t": event["sim_s"], "kind": KEY_EVENTS[name], "detail": str(detail)})
    moments.sort(key=lambda m: m["t"])
    return moments, rejected


def describe(event):
    return str(event.get("reason") or event.get("detail") or event.get("decision") or event.get("swept_path") or "")


def sample_at(run, t):
    index = min(max(bisect.bisect_left(run.times, t), 0), len(run.samples)-1)
    return run.samples[index]


def truth_in_odom(run):
    """Ground truth expressed in the path frame (odom or mission), aligned at the first common sample."""
    if not run.truth:
        return []
    t0, wx, wy, wyaw = run.truth[0]
    start = sample_at(run, t0)
    rotation = start["yaw"]-wyaw
    c, s = math.cos(rotation), math.sin(rotation)
    return [(t, start["x"]+c*(x-wx)-s*(y-wy), start["y"]+s*(x-wx)+c*(y-wy)) for t, x, y, _ in run.truth]


def footprint(robot_path=PROJECT_ROOT/"config/limo.json"):
    robot = json.loads(Path(robot_path).read_text())
    center = robot["wheelbase_m"]/2+robot["footprint_center_offset_m"][0]
    length, width = robot["footprint_size_m"]
    return center-length/2, center+length/2, width/2


def outline(sample, shape):
    back, front, half = shape
    c, s = math.cos(sample["yaw"]), math.sin(sample["yaw"])
    corners = [(back, -half), (front, -half), (front, half), (back, half), (back, -half)]
    return [(sample["x"]+c*a-s*b, sample["y"]+s*a+c*b) for a, b in corners]


COLOURS = {"forward": "#1f5fa8", "reverse": "#d9480f", "stopped": "#868e96"}
MARKERS = {"reversing": ("v", "#d9480f"), "stopped": ("s", "#495057"), "recovery": ("P", "#7048e8"),
           "interrupted": ("X", "#c92a2a"), "bay rejected": ("D", "#e67700"), "inspection": ("o", "#0c8599"),
           "parking manoeuvre": ("^", "#2b8a3e"), "parked": ("*", "#2b8a3e"), "failed": ("*", "#c92a2a")}


def draw_map(ax, run):
    if run.map_image is not None:
        ax.imshow(run.map_image, cmap="gray", vmin=0, vmax=255, extent=run.map_extent,
                  origin="upper", interpolation="nearest", alpha=0.9)


def draw_path(ax, run, until=None, truth=True):
    for segment in direction_segments([s for s in run.samples if until is None or s["t"] <= until]):
        xs, ys = zip(*segment["points"])
        ax.plot(xs, ys, color=COLOURS[segment["kind"]], lw=1.4, solid_capstyle="round")
    if truth:
        points = [p for p in truth_in_odom(run) if until is None or p[0] <= until]
        if points:
            ax.plot([p[1] for p in points], [p[2] for p in points], color="#2b8a3e", lw=0.8, ls="--",
                    label="ground truth (aligned at start)")


def frame_limits(ax, points, pad=4.0, aspect=0.6):
    xs, ys = zip(*points)
    x0, x1, y0, y1 = min(xs)-pad, max(xs)+pad, min(ys)-pad, max(ys)+pad
    if (y1-y0) < aspect*(x1-x0):
        grow = (aspect*(x1-x0)-(y1-y0))/2
        y0, y1 = y0-grow, y1+grow
    elif (x1-x0) < (y1-y0)/aspect:
        grow = ((y1-y0)/aspect-(x1-x0))/2
        x0, x1 = x0-grow, x1+grow
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")


def label_groups(run, moments, radius=0.8):
    """Number the moments, merging labels of moments that happened in almost the same place."""
    groups = []
    for number, moment in enumerate(moments, 1):
        sample = sample_at(run, moment["t"])
        for group in groups:
            if math.dist(group["at"], (sample["x"], sample["y"])) < radius:
                group["numbers"].append(number)
                break
        else:
            groups.append({"at": (sample["x"], sample["y"]), "numbers": [number]})
    for group in groups:
        numbers = group["numbers"]
        group["text"] = str(numbers[0]) if len(numbers) == 1 else f"{numbers[0]}-{numbers[-1]}" \
            if numbers == list(range(numbers[0], numbers[-1]+1)) else ",".join(map(str, numbers))
    return groups


def render_overview(run, out, shape, title=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    moments, rejected = key_moments(run)
    fig = plt.figure(figsize=(12, 8.5))
    grid = fig.add_gridspec(2, 2, height_ratios=[3.2, 1], width_ratios=[2.2, 1])
    ax, table, timeline = fig.add_subplot(grid[0, 0]), fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, :])
    draw_map(ax, run)
    draw_path(ax, run)
    labelled = [m for m in moments if m["kind"] != "stopped" or m["t"] > run.samples[0]["t"]+1.0]
    for moment in labelled:
        sample = sample_at(run, moment["t"])
        marker, colour = MARKERS[moment["kind"]]
        ax.plot(sample["x"], sample["y"], marker=marker, color=colour, ms=8, mec="white", mew=0.6, zorder=5)
    for group in label_groups(run, labelled):
        ax.annotate(group["text"], group["at"], xytext=(5, 5), textcoords="offset points", fontsize=7,
                    weight="bold", zorder=6, bbox={"boxstyle": "round,pad=0.15", "fc": "white", "ec": "none",
                                                   "alpha": 0.8})
    final = run.samples[-1]
    ax.fill(*zip(*outline(final, shape)), color="#2b8a3e" if run.result.get("status") == "parked" else "#c92a2a",
            alpha=0.35, zorder=4)
    ax.plot(run.samples[0]["x"], run.samples[0]["y"], "o", color="black", ms=6, zorder=5)
    frame_limits(ax, [(s["x"], s["y"]) for s in run.samples])
    ax.set_xlabel(f"{run.frame} x (m)")
    ax.set_ylabel(f"{run.frame} y (m)")
    handles = [Line2D([], [], color=c, lw=2, label=k) for k, c in COLOURS.items()]
    if run.truth:
        handles.append(Line2D([], [], color="#2b8a3e", lw=1, ls="--", label="ground truth"))
    ax.legend(handles=handles, loc="best", fontsize=8, framealpha=0.85)
    status = run.result.get("status", "unknown")
    reason = run.result.get("reason", "")
    ax.set_title(title or f"{run.folder.name}: {status} after {run.samples[-1]['t']:.0f} s\n{reason}"[:140],
                 fontsize=9)

    table.axis("off")
    lines = [f"{n:>2}  {m['t']:6.1f} s  {m['kind']}: {m['detail']}"[:58] for n, m in enumerate(labelled, 1)]
    if len(lines) > 34:
        lines = lines[:16]+[f"    ... {len(lines)-32} more ..."]+lines[-16:]
    if rejected:
        lines += ["", "survey goals rejected:"]+[f"   {k or 'unspecified'}: {v}" for k, v in sorted(rejected.items())]
    table.text(0, 1, "\n".join(lines), va="top", family="monospace", fontsize=7)

    times = np.array(run.times)
    timeline.plot(times, [s["v"] for s in run.samples], color="#343a40", lw=0.9)
    timeline.axhline(0, color="#adb5bd", lw=0.6)
    for number, moment in enumerate(labelled, 1):
        marker, colour = MARKERS[moment["kind"]]
        timeline.axvline(moment["t"], color=colour, lw=0.6, alpha=0.6)
        timeline.text(moment["t"], timeline.get_ylim()[1], str(number), fontsize=6, ha="center", va="bottom")
    timeline.set_xlim(times[0], times[-1])
    timeline.set_title("odometry speed; numbered lines match the key moments", fontsize=8, loc="left")
    timeline.set_xlabel("simulation time (s)")
    timeline.set_ylabel("speed (m/s)")
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)


def render_snapshot(run, t, out, shape, radius=9.0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    sample = sample_at(run, t)
    fig, ax = plt.subplots(figsize=(6, 6))
    draw_map(ax, run)
    draw_path(ax, run, until=sample["t"])
    ax.fill(*zip(*outline(sample, shape)), color="#1f5fa8", alpha=0.45)
    nearby = [e for e in run.events if abs(e["sim_s"]-sample["t"]) <= 3.0
              and e.get("event") not in ("particle_tracking", "opening_measured", "bay_observed")]
    text = "\n".join(f"{e['sim_s']:.1f} s {e['event']}: {describe(e)}"[:70]
                     for e in nearby[-8:])
    ax.text(0.01, 0.01, text, transform=ax.transAxes, fontsize=6.5, family="monospace", va="bottom",
            bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "none"})
    ax.set_xlim(sample["x"]-radius, sample["x"]+radius)
    ax.set_ylim(sample["y"]-radius, sample["y"]+radius)
    ax.set_aspect("equal")
    ax.set_title(f"t = {sample['t']:.1f} s  v = {sample['v']:+.2f} m/s  {sample['phase']} / {sample['guard']}",
                 fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)


def render_gif(run, out, shape, step_s=1.0, fps=10):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    times = np.arange(run.samples[0]["t"], run.samples[-1]["t"]+step_s, step_s)
    fig, ax = plt.subplots(figsize=(7, 5.5))
    draw_map(ax, run)
    frame_limits(ax, [(s["x"], s["y"]) for s in run.samples])
    trail, = ax.plot([], [], color="#1f5fa8", lw=1.3)
    car = ax.fill([], [], color="#d9480f", alpha=0.6)[0]
    label = ax.set_title("")
    points = [(s["t"], s["x"], s["y"]) for s in run.samples]

    def update(t):
        visible = [p for p in points if p[0] <= t]
        trail.set_data([p[1] for p in visible], [p[2] for p in visible])
        sample = sample_at(run, t)
        car.set_xy(outline(sample, shape))
        label.set_text(f"t = {sample['t']:.0f} s   {sample['phase']}")
        return trail, car, label

    FuncAnimation(fig, update, frames=times, blit=False).save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path, help="run folder containing run.csv and decisions.jsonl")
    parser.add_argument("--out", type=Path, help="overview image (default <run>/replay.png)")
    parser.add_argument("--at", type=float, action="append", default=[],
                        help="also render a snapshot at this simulation time (repeatable)")
    parser.add_argument("--gif", type=Path, help="also render an animation to this .gif")
    parser.add_argument("--step", type=float, default=1.0, help="seconds of simulation per GIF frame")
    parser.add_argument("--robot", type=Path, default=PROJECT_ROOT/"config/limo.json")
    parser.add_argument("--json", action="store_true", help="print the key moments as JSON")
    args = parser.parse_args()

    run = load(args.run)
    shape = footprint(args.robot)
    moments, rejected = key_moments(run)
    out = args.out or args.run/"replay.png"
    render_overview(run, out, shape)
    written = [out]
    for t in args.at:
        path = out.with_name(f"{out.stem}_t{t:.0f}{out.suffix}")
        render_snapshot(run, t, path, shape)
        written.append(path)
    if args.gif:
        render_gif(run, args.gif, shape, args.step)
        written.append(args.gif)
    if args.json:
        print(json.dumps({"result": run.result, "moments": moments, "rejected_survey_goals": rejected}, indent=1))
    else:
        print(f"{run.result.get('status')} ({run.result.get('reason', '')}) after {run.samples[-1]['t']:.1f} s")
        for moment in moments:
            print(f"{moment['t']:7.1f} s  {moment['kind']}: {moment['detail']}")
    for path in written:
        print(f"wrote {path}")


if __name__ == "__main__":
    main()
