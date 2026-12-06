"""Near-boundary gap-width cases (GW-2..GW+2, GE-1, GE+1) generated from S3.

Each case is a copy of worlds/case_s3.sdf in which only two things change:

* the two cars beside the S3 bay (car_S3_-1, car_S3_1) move apart so the
  opening between their facing envelope edges has the nominal width, and
* the robot starts west of the bay, facing east along the same aisle.

Two widths are bracketed (docs/BOUNDARY_CASES.md):

* GW, the footprint threshold: body width (config/limo.json) plus twice the
  parking clearance (config/parking.json), 2.12 + 2 x 0.10 = 2.32 m. The four
  widths sit one and two map cells (grid_resolution_m, 0.12 m) either side.
* GE, the full check's entry-search limit: the narrowest opening for which
  wp3_manoeuvre.reverse_entries finds an entry, a property of that search and
  not a feasibility boundary. ENTRY_SEARCH_LIMIT_M is the centre of the band
  measured by scripts/entry_limit_sweep.py, on the same 0.12 m grid
  (2.32 + 9 cells = 3.40 m); GE-1/GE+1 sit one cell either side.

Every label ("expected") follows the footprint threshold, never a method
under test. Each neighbour is placed at x = goal_x +/- (width/2 + half_x),
with half_x the surveyed envelope's half-extent along x.

Only the generated entries of config/parking_scenarios.json and
config/scene_ground_truth.json are rewritten; the others keep every byte.
Re-running gives byte-identical files. Labels are evaluation data only.
"""

import argparse
import copy
import json
import math
from pathlib import Path
import re

from .generate_world import numbers
from .scene_geometry import overlaps, rectangle
from . import scene_scenarios as suite
from .. import PROJECT_ROOT


ROOT = PROJECT_ROOT
SOURCE_CASE = "S3"
NEIGHBOURS = ("car_S3_-1", "car_S3_1")  # west, east of the bay
ENTRY_SEARCH_LIMIT_M = 3.40
ENTRY_SEARCH_SWEEP_M = {"zero_shift": 3.34, "alignment_band": [3.32, 3.48]}
# (ID, threshold family, map cells from that threshold)
STEPS = (("GW-2", "footprint", -2), ("GW-1", "footprint", -1), ("GW+1", "footprint", 1),
         ("GW+2", "footprint", 2), ("GE-1", "entry", -1), ("GE+1", "entry", 1))
# Rear axle level with the bay's west side, on S3's start line and heading.
START_REAR_AXLE_X = -18.0
START_Y, START_YAW_DEG = -10.475, 0.0
SCENARIO_FILES = ("config/parking_scenarios.json", "config/scene_ground_truth.json")


def case_ids():
    return [case_id for case_id, _, _ in STEPS]


def world_name(case_id):
    return f"worlds/case_{case_id.lower()}.sdf"


def required_width(robot, parking):
    return robot["footprint_size_m"][1] + 2 * parking["parking_clearance_m"]


def half_extent_x(car):
    """Half-extent along world x of the surveyed (rectangular) car envelope."""
    length, width = car["envelope_m"][:2]
    yaw = car["yaw_rad"]
    return (abs(math.cos(yaw)) * length + abs(math.sin(yaw)) * width) / 2


def measured_opening(cars):
    """Distance along world x between the facing envelope edges of the two neighbours."""
    west, east = (rectangle(car["position_m"], car["envelope_m"][0], car["envelope_m"][1], car["yaw_rad"])
                  for car in cars)
    return min(x for x, _ in east) - max(x for x, _ in west)


def start_pose(robot):
    yaw = math.radians(START_YAW_DEG)
    offset = robot["wheelbase_m"] / 2
    return [round(START_REAR_AXLE_X + offset * math.cos(yaw), 4),
            round(START_Y + offset * math.sin(yaw), 4), START_YAW_DEG]


def start_footprint(robot, pose, extra=0.0):
    """Body rectangle of the LIMO at a model pose."""
    length, width = robot["footprint_size_m"]
    offset = robot["footprint_center_offset_m"][0]
    yaw = math.radians(pose[2])
    centre = (pose[0] + offset * math.cos(yaw), pose[1] + offset * math.sin(yaw))
    return rectangle(centre, length + extra, width + extra, yaw)


def _pose_pattern(model):
    return (r'(\n    <model name="' + re.escape(model) + r'"[^>]*>\n(?:      <[^>]*>[^<\n]*</[^>]*>\n)*?'
            r'      <pose>)([^<]*)(</pose>)')


def replace_model_pose(text, model, pose):
    """Replace the first <pose> of a top-level model, leaving every other byte."""
    pattern = re.compile(_pose_pattern(model))
    matches = pattern.findall(text)
    if len(matches) != 1:
        raise ValueError(f"Expected one pose for model {model}, found {len(matches)}")
    return pattern.sub(lambda m: m.group(1) + numbers(pose) + m.group(3), text, count=1)


def model_pose(text, model):
    match = re.search(_pose_pattern(model), text)
    if match is None:
        raise ValueError(f"No pose for model {model}")
    return [float(v) for v in match.group(2).split()]


def region(width, required):
    """Independent feasibility, and where the opening sits against the search limit."""
    if width < required:
        return "infeasible"
    return ("feasible_below_entry_search_limit" if width < ENTRY_SEARCH_LIMIT_M
            else "feasible_above_entry_search_limit")


def build_case(base, case_id, family, cells, width, required, s3_world, robot, cars, truth):
    goal_x = base["goal_pose_m_deg"][0]
    moved = {}
    world = s3_world
    for direction, name in zip((-1, 1), NEIGHBOURS):
        car = cars[name]
        x = goal_x + direction * (width / 2 + half_extent_x(car))
        world = replace_model_pose(world, name, [x, *model_pose(world, name)[1:]])
        moved[name] = {"position_m": [round(x, 7), *car["position_m"][1:]]}
    spawn = start_pose(robot)
    world = replace_model_pose(world, "parking_robot",
                               [spawn[0], spawn[1], 0.03, 0.0, 0.0, math.radians(spawn[2])])
    margin = width - required
    side = "below" if cells < 0 else "above"
    if family == "footprint":
        relation = ("below the 2.12 m body width" if width < robot["footprint_size_m"][1]
                    else "fits the body but is below the padded width" if margin < 0
                    else "wider than the padded width")
        name = f"Gap width {width:.2f} m ({margin:+.2f} m vs {required:.2f} m)"
        reason = (f"{width:.2f} m opening is {relation} ({required:.2f} m = body width + 2 x parking "
                  f"clearance); {abs(cells)} map cell(s) {side} the footprint threshold.")
    else:
        name = (f"Entry search limit {width:.2f} m ({width-ENTRY_SEARCH_LIMIT_M:+.2f} m vs "
                f"{ENTRY_SEARCH_LIMIT_M:.2f} m)")
        reason = (f"{width:.2f} m opening is feasible ({margin:+.2f} m vs the {required:.2f} m footprint "
                  f"threshold); {abs(cells)} map cell {side} the full check's {ENTRY_SEARCH_LIMIT_M:.2f} m "
                  f"entry-search limit, so " + ("its short entry search is expected to find no entry "
                  "(an unnecessary rejection)." if cells < 0 else "both methods should accept."))
    zone = base["target_zone_xyxy_m"]
    entry = {
        "id": case_id,
        "name": name,
        "kind": "gap_width_boundary" if family == "footprint" else "entry_search_limit_boundary",
        "expected": "ACCEPT" if margin >= 0 else "REJECT",
        "reason": reason,
        "opening_width_m": round(width, 6),
        "required_width_m": round(required, 6),
        "width_margin_m": round(margin, 6),
        "entry_search_limit_m": ENTRY_SEARCH_LIMIT_M,
        "entry_search_margin_m": round(width - ENTRY_SEARCH_LIMIT_M, 6),
        "threshold_region": region(width, required),
        "variant_of": SOURCE_CASE,
        "goal_pose_m_deg": list(base["goal_pose_m_deg"]),
        "spawn_pose_m_deg": spawn,
        "target_zone_xyxy_m": [round(goal_x - width / 2, 6), zone[1], round(goal_x + width / 2, 6), zone[3]],
        "car_overrides": moved,
    }
    # Sedan-sized padded check, as for the S1-S6 entries.
    obstacles = suite.obstacle_polygons(suite.case_bays(truth["bays"], entry))
    entry["static_goal_collisions"] = suite.pose_collisions(entry["goal_pose_m_deg"], obstacles)
    entry["static_goal_fits"] = not entry["static_goal_collisions"]
    measured = measured_opening([dict(cars[name], **moved[name]) for name in NEIGHBOURS])
    if abs(measured - width) > 1e-6:
        raise ValueError(f"{case_id}: opening {measured:.6f} m differs from {width:.6f} m")
    check_start(case_id, robot, spawn, obstacles)
    return entry, world


def check_start(case_id, robot, spawn, obstacles):
    body = start_footprint(robot, spawn)
    hits = [name for name, polygon in obstacles if overlaps(body, polygon)]
    if hits:
        raise ValueError(f"{case_id}: start overlaps {hits}")
    # Inside the asphalt, south of the median and north of the south curb.
    if not all(-24 < x < 24 and -17.395 < y < -0.6 for x, y in body):
        raise ValueError(f"{case_id}: start leaves the south aisle")


def build(root=ROOT):
    """Return {relative path: bytes} for the case worlds and the two config files."""
    root = Path(root)
    robot = json.loads((root/"config/limo.json").read_text())
    parking = json.loads((root/"config/parking.json").read_text())
    texts = {path: (root/path).read_text(encoding="utf-8") for path in SCENARIO_FILES}
    manifest, truth = (json.loads(texts[path]) for path in SCENARIO_FILES)
    s3_world = (root/world_name(SOURCE_CASE)).read_text(encoding="utf-8")
    base = next(case for case in truth["scenarios"] if case["id"] == SOURCE_CASE)
    cars = {bay["car"]["model_name"]: bay["car"] for bay in truth["bays"] if bay["occupied"]}
    required = required_width(robot, parking)
    resolution = parking["grid_resolution_m"]
    cells = (ENTRY_SEARCH_LIMIT_M - required) / resolution
    if abs(cells - round(cells)) > 1e-6:
        raise ValueError("ENTRY_SEARCH_LIMIT_M must lie on the map-cell grid that starts at the required width")
    outputs, entries = {}, []
    for case_id, family, cells in STEPS:
        anchor = required if family == "footprint" else ENTRY_SEARCH_LIMIT_M
        width = round(anchor + cells * resolution, 6)
        entry, world = build_case(base, case_id, family, cells, width, required, s3_world, robot, cars, truth)
        entries.append(entry)
        outputs[world_name(case_id)] = world.encode("utf-8")
    ids = set(case_ids())
    for path, data, key in ((SCENARIO_FILES[0], manifest, "cases"), (SCENARIO_FILES[1], truth, "scenarios")):
        kept = [case for case in data[key] if case["id"] not in ids]
        data[key] = kept + copy.deepcopy(entries)
        outputs[path] = (json.dumps(data, indent=2) + "\n").encode("utf-8")
    return outputs


def write(outputs, output_dir):
    for relative, data in outputs.items():
        path = Path(output_dir)/relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--root", type=Path, default=ROOT, help="Package directory to read (default: this package)")
    parser.add_argument("--output-dir", type=Path, help="Where to write (default: --root)")
    parser.add_argument("--check", action="store_true", help="Fail if the files on disk differ from the generator")
    args = parser.parse_args()
    try:
        outputs = build(args.root)
    except (ValueError, KeyError, StopIteration) as error:
        parser.exit(1, f"FAIL: {error}\n")
    if args.check:
        stale = [path for path, data in outputs.items()
                 if not (args.root/path).is_file() or (args.root/path).read_bytes() != data]
        if stale:
            parser.exit(1, f"FAIL: out of date: {', '.join(stale)}; run without --check\n")
        print(f"PASS: {len(outputs)} generated files are up to date.")
        return
    write(outputs, args.output_dir or args.root)
    for path in outputs:
        print(f"wrote {path}")


if __name__ == "__main__":
    main()
