"""Check Markov-to-particle-filter localisation in recorded runs against ground truth.

For each run folder this reports the seeded start offset, how long the Markov grid
search took to hand over to the particle filter, when the car started navigating on
the particle-filter pose, the particle-filter position and heading error against
Gazebo ground truth over time, relocalisations, and the scan-match quality. When
run.csv logs the pose the mission tracked (mission_x/y/heading), its error is
reported too. Raw odometry error is reported alongside for comparison. Ground truth
is read only here, after the run.
"""

import argparse
import bisect
import csv
import json
import math
from pathlib import Path

CONVERGED_M = 0.30
CONVERGED_HOLD_S = 5.0


def wrap(angle):
    return (angle+math.pi) % (2*math.pi)-math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], wrap(a[2]+b[2]))


def invert(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2])


def _float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def read_rows(folder):
    with open(folder/"run.csv", newline="") as handle:
        return list(csv.DictReader(handle))


def truth_lookup(folder, rows):
    """Return a function sim time -> true rear-axle pose, from run.csv or ground_truth.csv."""
    stamps, poses = [], []
    for row in rows:
        values = [_float(row.get(k)) for k in ("sim_s", "world_rear_x", "world_rear_y", "world_heading")]
        if None not in values:
            stamps.append(values[0])
            poses.append(tuple(values[1:]))
    separate = folder/"ground_truth.csv"
    if not stamps and separate.is_file():
        with open(separate, newline="") as handle:
            for row in csv.DictReader(handle):
                values = [_float(row.get(k)) for k in ("stamp_s", "world_rear_x", "world_rear_y", "world_heading")]
                if None not in values:
                    stamps.append(values[0])
                    poses.append(tuple(values[1:]))
        order = sorted(range(len(stamps)), key=stamps.__getitem__)
        stamps, poses = [stamps[i] for i in order], [poses[i] for i in order]
    if not stamps:
        return None

    def lookup(t, tolerance=0.15):
        index = bisect.bisect_right(stamps, t)-1
        if index < 0 or t-stamps[index] > tolerance:
            return None
        return poses[index]
    return lookup


def estimate_series(rows, truth):
    """Particle-filter and odometry error against ground truth over time.

    The map frame is tied to the world by the first SLAM pose, as in evaluate_run.py,
    so the particle-filter error also includes any SLAM map distortion after start-up.
    Odometry is tied to the world at the first sample. The mission (tracked) pose, when
    logged, uses the same tie as the frame it is in: the SLAM tie for the map frame,
    the odometry tie for the odom frame.
    """
    anchor = odom_anchor = None
    series = []
    for row in rows:
        t = _float(row.get("sim_s"))
        world = truth(t) if t is not None else None
        if world is None:
            continue
        odom = tuple(_float(row.get(k)) for k in ("odom_x", "odom_y", "odom_heading"))
        if None not in odom and odom_anchor is None:
            odom_anchor = compose(world, invert(odom))
        source = row.get("navigation_source", "")
        mapped = tuple(_float(row.get(k)) for k in ("nav_map_x", "nav_map_y", "nav_map_heading"))
        if source == "slam_toolbox" and None not in mapped and anchor is None:
            anchor = compose(world, invert(mapped))
        entry = {"t": t, "source": source, "pf_error": None, "pf_heading_deg": None, "odom_error": None}
        mission = tuple(_float(row.get(k)) for k in ("mission_x", "mission_y", "mission_heading"))
        mission_anchor = odom_anchor if row.get("mission_frame") == "odom" else anchor
        if None not in mission and mission_anchor is not None:
            estimate = compose(mission_anchor, mission)
            entry["mission_error"] = math.hypot(estimate[0]-world[0], estimate[1]-world[1])
            entry["mission_heading_deg"] = math.degrees(abs(wrap(estimate[2]-world[2])))
        if None not in odom and odom_anchor is not None:
            o = compose(odom_anchor, odom)
            entry["odom_error"] = math.hypot(o[0]-world[0], o[1]-world[1])
        if source == "particle_filter" and anchor is not None and None not in mapped:
            estimate = compose(anchor, mapped)
            entry["pf_error"] = math.hypot(estimate[0]-world[0], estimate[1]-world[1])
            entry["pf_heading_deg"] = math.degrees(abs(wrap(estimate[2]-world[2])))
        series.append(entry)
    return series, anchor


def raw_estimates(rows, events, truth, anchor):
    """Error of the filter's own estimate, before the navigation pose bounds it to SLAM.

    Markov and particle-filter events log the lidar pose in the map frame. The lidar
    offset from the rear axle is recovered from the odometry pose and the odometry
    lidar pose logged with the same event.
    """
    if anchor is None:
        return []
    stamps = [_float(row.get("sim_s")) for row in rows]
    out = []
    for event in events:
        if event.get("event") not in ("markov_search", "markov_initialized_particles", "particle_tracking",
                                      "particle_low_confidence", "particle_relocalizing"):
            continue
        if "map_laser_pose" not in event or "odom_laser_pose" not in event:
            continue
        t = event.get("sensor_stamp", event["sim_s"])
        index = min(max(bisect.bisect_left(stamps, t), 0), len(rows)-1)
        odom = tuple(_float(rows[index].get(k)) for k in ("odom_x", "odom_y", "odom_heading"))
        world = truth(t, tolerance=0.3)
        if None in odom or world is None:
            continue
        laser_offset = compose(invert(odom), tuple(event["odom_laser_pose"]))
        rear = compose(compose(anchor, tuple(event["map_laser_pose"])), invert(laser_offset))
        out.append({"t": t, "stage": "markov" if event["event"].startswith("markov") else "particle",
                    "error": math.hypot(rear[0]-world[0], rear[1]-world[1])})
    return out


def first(events, name):
    return next((e for e in events if e.get("event") == name), None)


def converged_time(series, start):
    """First time after start from which the particle-filter error stays under CONVERGED_M for CONVERGED_HOLD_S."""
    candidate = None
    for entry in series:
        if entry["t"] < start or entry["pf_error"] is None:
            continue
        if entry["pf_error"] <= CONVERGED_M:
            candidate = entry["t"] if candidate is None else candidate
            if entry["t"]-candidate >= CONVERGED_HOLD_S:
                return candidate
        else:
            candidate = None
    return None


def rms(values):
    return math.sqrt(sum(v*v for v in values)/len(values)) if values else None


def analyse(folder):
    folder = Path(folder)
    rows = read_rows(folder)
    events = [json.loads(line) for line in (folder/"decisions.jsonl").read_text().splitlines() if line.strip()]
    result_path = folder/"result.json"
    result = json.loads(result_path.read_text()) if result_path.is_file() else {}
    started = first(events, "markov_localization_started")
    seeded = first(events, "markov_initialized_particles")
    enabled = first(events, "particle_pose_enabled_for_navigation")
    offset = started.get("initial_offset", [0.0, 0.0, 0.0]) if started else None
    tracking = [e for e in events if e.get("event") == "particle_tracking"]
    report = {
        "run": folder.name,
        "status": result.get("status") or "stopped",
        "seed_offset_m": math.hypot(offset[0], offset[1]) if offset else None,
        "seed_offset_deg": math.degrees(abs(offset[2])) if offset else None,
        "markov_started_s": started["sim_s"] if started else None,
        "handover_s": seeded["sim_s"]-started["sim_s"] if started and seeded else None,
        "navigation_on_pf_s": enabled["sim_s"] if enabled else None,
        "relocalisations": sum(e.get("event") == "particle_relocalizing" for e in events),
        "low_confidence": sum(e.get("event") == "particle_low_confidence" for e in events),
        "pose_unavailable": sum(e.get("event") in ("single_pass_particle_pose_unavailable",
                                                   "particle_pose_unavailable") for e in events),
        "scan_match_mean": (sum(e["scan_match"] for e in tracking if "scan_match" in e)
                            / max(1, sum("scan_match" in e for e in tracking))) if tracking else None,
        "cluster_mass_min": min((e["cluster_mass"] for e in tracking if "cluster_mass" in e), default=None),
    }
    truth = truth_lookup(folder, rows)
    series, anchor = estimate_series(rows, truth) if truth else ([], None)
    pf = [e for e in series if e["pf_error"] is not None]
    if pf:
        report.update({
            "pf_samples": len(pf),
            "pf_rmse_m": rms([e["pf_error"] for e in pf]),
            "pf_max_m": max(e["pf_error"] for e in pf),
            "pf_final_m": pf[-1]["pf_error"],
            "pf_heading_rmse_deg": rms([e["pf_heading_deg"] for e in pf]),
            "pf_first_error_m": pf[0]["pf_error"],
            "converged_s": converged_time(series, pf[0]["t"]),
        })
    tracked = [e for e in series if "mission_error" in e]
    if tracked:
        report.update({
            "mission_samples": len(tracked),
            "mission_rmse_m": rms([e["mission_error"] for e in tracked]),
            "mission_max_m": max(e["mission_error"] for e in tracked),
            "mission_final_m": tracked[-1]["mission_error"],
            "mission_heading_rmse_deg": rms([e["mission_heading_deg"] for e in tracked]),
        })
    odom = [e["odom_error"] for e in series if e["odom_error"] is not None]
    if odom:
        report["odom_final_m"] = odom[-1]
    raw = raw_estimates(rows, events, truth, anchor) if truth else []
    particle = [r for r in raw if r["stage"] == "particle"]
    handover = particle[0]["t"] if particle else math.inf
    markov = [r for r in raw if r["stage"] == "markov" and r["t"] <= handover]
    if markov:
        report["markov_final_m"] = markov[-1]["error"]
    if particle:
        report["raw_pf_first_m"] = particle[0]["error"]
        report["raw_pf_rmse_m"] = rms([r["error"] for r in particle])
        report["raw_pf_final_m"] = particle[-1]["error"]
    return report, series, events, raw


COLUMNS = [("run", "Run", "{}"), ("status", "Outcome", "{}"), ("seed_offset_m", "Seed offset (m)", "{:.2f}"),
           ("seed_offset_deg", "Seed offset (deg)", "{:.1f}"), ("handover_s", "Markov to PF (s)", "{:.1f}"),
           ("markov_final_m", "Markov estimate error (m)", "{:.2f}"),
           ("raw_pf_first_m", "Filter error at handover (m)", "{:.2f}"),
           ("raw_pf_final_m", "Filter error at end (m)", "{:.2f}"),
           ("relocalisations", "Relocalisations", "{}"), ("pf_rmse_m", "Navigation pose RMSE (m)", "{:.2f}"),
           ("odom_final_m", "Odometry error at end (m)", "{:.2f}")]
MISSION_COLUMNS = [("mission_rmse_m", "Mission pose RMSE (m)", "{:.2f}"),
                   ("mission_final_m", "Mission pose error at end (m)", "{:.2f}")]


def markdown_table(reports):
    def cell(report, key, fmt):
        value = report.get(key)
        return "-" if value is None else fmt.format(value)
    columns = COLUMNS+(MISSION_COLUMNS if any("mission_rmse_m" in r for r in reports) else [])
    lines = ["| "+" | ".join(title for _, title, _ in columns)+" |", "|"+"---|"*len(columns)]
    for report in reports:
        lines.append("| "+" | ".join(cell(report, key, fmt) for key, _, fmt in columns)+" |")
    return "\n".join(lines)


def plot(analyses, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (top, bottom) = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)
    raw_axis = top
    colours = plt.cm.viridis
    largest = max([a[0].get("seed_offset_m") or 0 for a in analyses]+[1e-6])
    for report, series, events, raw in analyses:
        colour = colours(0.85*(report.get("seed_offset_m") or 0)/largest)
        label = f"{report['run'][-12:]}  seed {report.get('seed_offset_m') or 0:.2f} m"
        estimates = [(r["t"], r["error"]) for r in raw]
        if estimates:
            raw_axis.plot(*zip(*estimates), color=colour, lw=1.1, label=label)
            markov = [(r["t"], r["error"]) for r in raw if r["stage"] == "markov"]
            if markov:
                raw_axis.plot(*zip(*markov), "o", color=colour, ms=3)
        odom = [(e["t"], e["odom_error"]) for e in series if e["odom_error"] is not None]
        if odom:
            bottom.plot(*zip(*odom), color=colour, lw=1.1)
        for event in events:
            if event.get("event") == "particle_relocalizing":
                top.axvline(event["sim_s"], color=colour, lw=0.6, ls=":")
    top.axhline(CONVERGED_M, color="#c92a2a", lw=0.7, ls="--")
    top.set_ylabel("estimate error (m)")
    top.set_title("Markov (dots) and particle-filter estimate error against ground truth (dotted: relocalisation)",
                  fontsize=9)
    top.legend(fontsize=7)
    bottom.set_ylabel("odometry error (m)")
    bottom.set_xlabel("simulation time (s)")
    bottom.set_title("Raw odometry error, aligned at the start, for comparison", fontsize=9)
    for ax in (top, bottom):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+", type=Path, help="run folders (each with run.csv and decisions.jsonl)")
    parser.add_argument("--plot", type=Path, help="write an error-over-time figure to this PNG")
    parser.add_argument("--json", type=Path, help="write the per-run reports to this JSON file")
    args = parser.parse_args()
    analyses = [analyse(folder) for folder in args.runs]
    reports = [analysis[0] for analysis in analyses]
    print(markdown_table(reports))
    if args.json:
        args.json.write_text(json.dumps(reports, indent=1))
    if args.plot:
        plot(analyses, args.plot)
        print(f"wrote {args.plot}")


if __name__ == "__main__":
    main()
