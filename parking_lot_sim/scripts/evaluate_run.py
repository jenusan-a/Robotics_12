#!/usr/bin/env python3
"""Evaluate a completed Gazebo recording against independent scene geometry."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from ground_truth_io import align_ground_truth, read_ground_truth

from parking_core import Footprint, inverse
from patrol_route import Point, transform, wrap
from scene_geometry import overlaps, rectangle
from scene_scenarios import obstacle_polygons


def pose(row, x, y, yaw):
    return Point(float(row[x]), float(row[y]), float(row[yaw]), 0)


def origin(point):
    return point.x, point.y, point.yaw


def opening_evidence(events, samples, truth):
    """Match anonymous opening measurements to the experiment after the run."""
    references = {case["id"]: case for case in truth["scenarios"]}
    measurements = {"1": [], "2": [], "4": []}
    for event in events:
        if event["event"] != "opening_measured":
            continue
        stamp = event["measured_sim_s"]
        row, world = min(samples, key=lambda sample: abs(float(sample[0]["sim_s"])-stamp))
        if abs(float(row["sim_s"])-stamp) > 0.5:
            continue
        odom = pose(row, "odom_x", "odom_y", "odom_heading")
        mouth = transform(transform(Point(*event["mouth_odom"], 0), inverse(origin(odom))), origin(world))
        for station, reference in (("1", "S4"), ("2", "S5"), ("4", "S2")):
            case = references[reference]
            x, _, yaw = case["goal_pose_m_deg"]
            _, y0, _, y1 = case["target_zone_xyxy_m"]
            if (abs(mouth.x-x) <= 1.6 and y0-2.2 <= mouth.y <= y1+2.2
                    and abs(wrap(mouth.yaw-math.radians(yaw))) <= math.radians(25)):
                measurements[station].append({**event, "mouth_world": origin(mouth)})
    return measurements


def point_segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    scale = ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/(dx*dx+dy*dy)
    scale = min(1.0, max(0.0, scale))
    return math.hypot(point[0]-a[0]-scale*dx, point[1]-a[1]-scale*dy)


def polygon_distance(a, b):
    if overlaps(a, b):
        return 0.0
    return min(point_segment_distance(p, x, y) for points, edges in ((a, b), (b, a))
               for p in points for x, y in zip(edges, edges[1:]+edges[:1]))


def steering_width(row, footprint):
    angles = [abs(float(row[key])) for key in ("steering_left", "steering_right") if row[key]]
    return footprint.parked_half_width if len(angles) == 2 and max(angles) <= 0.12 else footprint.half_width


def overview_collision_boxes(project):
    world = ET.parse(project/"worlds/parking_lot.sdf").getroot().find("world")
    for model in world.findall("model"):
        name = model.get("name")
        if name == "parking_robot" or name == "ground_and_asphalt" or name.startswith("car_"):
            continue
        frame = [float(value) for value in model.findtext("pose").split()]
        for box in model.findall("link/collision"):
            size = box.findtext("geometry/box/size")
            radius = box.findtext("geometry/cylinder/radius") or box.findtext("geometry/sphere/radius")
            if size is None and radius is None:
                continue
            x, y, _, _, _, yaw = [float(value) for value in box.findtext("pose", "0 0 0 0 0 0").split()]
            if size is not None:
                length, width, _ = map(float, size.split())
            else:
                length = width = 2*float(radius)
            point = transform(Point(x, y, yaw, 0), (frame[0], frame[1], frame[5]))
            yield name+"/"+box.get("name"), rectangle((point.x, point.y), length, width, point.yaw)


def exploration_environment_checks(samples, footprint, truth):
    center = (footprint.back+footprint.front)/2
    pedestrian_corridors = []
    for person in truth["pedestrians"]:
        (x0, y0), (x1, y1) = person["start"], person["end"]
        pedestrian_corridors.append(rectangle(((x0+x1)/2, (y0+y1)/2),
                                               math.hypot(x1-x0, y1-y0)+1.0, 1.0,
                                               math.atan2(y1-y0, x1-x0)))
    pedestrian_clearance = math.inf
    angles = [math.atan2(world.y, world.x) for _, world in samples]
    winding = low = high = 0.0
    for previous, angle in zip(angles, angles[1:]):
        winding += wrap(angle-previous)
        low, high = min(low, winding), max(high, winding)
    for row, world in samples:
        body = (world.x+center*math.cos(world.yaw), world.y+center*math.sin(world.yaw))
        shape = rectangle(body, footprint.front-footprint.back, 2*steering_width(row, footprint), world.yaw)
        for corridor in pedestrian_corridors:
            pedestrian_clearance = min(pedestrian_clearance, polygon_distance(shape, corridor))
    return (pedestrian_clearance if math.isfinite(pedestrian_clearance) else None,
            math.degrees(high-low))


def evaluate_navigation(samples, events):
    synchronized = [(row, world) for row, world in samples if row.get("navigation_source")
                    and abs(float(row["odom_stamp_s"])-float(row["world_stamp_s"])) <= 0.15]
    reference = next(((row, world) for row, world in synchronized
                      if row["navigation_source"] == "slam_toolbox"), None)
    if reference is None:
        return None
    row, world_anchor = reference
    map_anchor = pose(row, "nav_map_x", "nav_map_y", "nav_map_heading")
    errors, heading_errors = [], []
    for row, world in synchronized:
        if row["navigation_source"] != "particle_filter":
            continue
        mapped = pose(row, "nav_map_x", "nav_map_y", "nav_map_heading")
        estimated = transform(transform(mapped, inverse(origin(map_anchor))), origin(world_anchor))
        errors.append(math.hypot(estimated.x-world.x, estimated.y-world.y))
        heading_errors.append(math.degrees(abs(wrap(estimated.yaw-world.yaw))))
    handoffs = Counter(event["event"] for event in events)
    return {
        "alignment": "Initial SLAM navigation pose aligned to Gazebo; includes map distortion after startup",
        "markov_to_particle_handoffs": handoffs["markov_initialized_particles"],
        "particle_navigation_activations": handoffs["particle_pose_enabled_for_navigation"],
        "particle_relocalizations": handoffs["particle_relocalizing"],
        "particle_samples": len(errors),
        "position_rmse_m": math.sqrt(sum(error**2 for error in errors)/len(errors)) if errors else None,
        "heading_rmse_deg": math.sqrt(sum(error**2 for error in heading_errors)/len(heading_errors))
        if heading_errors else None,
    }


def evaluate_single_pass(run, result, events, samples, report, settings):
    explore = result.get("course_mode") == "explore"
    start_event = "exploration_started" if explore else "single_pass_started"
    commit_event = "exploration_parking_committed" if explore else "single_pass_parking_committed"
    start_records = [event for event in events if event["event"] == start_event]
    starts = [event["sim_s"] for event in start_records]
    commits = [event for event in events if event["event"] == commit_event]
    activated = [event["sim_s"] for event in events if event["event"] == "particle_pose_enabled_for_navigation"]
    seeded = [event["sim_s"] for event in events if event["event"] == "markov_initialized_particles"]
    still_since = float(result["sim_s"])-settings["standstill_s"]
    stationary = [(row, world) for row, world in samples
                  if still_since-0.30 <= float(row["sim_s"]) <= float(result["sim_s"])+0.05
                  and row["phase"] == "verifying_park" and row["odom_v"]]
    still = False
    if len(stationary) >= 2:
        first, anchor = stationary[0]
        last, _ = stationary[-1]
        still = (float(first["sim_s"]) <= still_since+0.25
                 and float(last["sim_s"]) >= float(result["sim_s"])-0.30
                 and all(abs(float(row["odom_v"])) <= 0.035
                         and math.hypot(world.x-anchor.x, world.y-anchor.y) <= 0.07
                         for row, world in stationary))
    clearance = report["sampled_static_clearance_m"]
    ordered = bool(len(starts) == 1 and commits and all(starts[0] <= event["sim_s"] for event in commits)
                   and not any(event["event"] in ("return_home", "lap_one_complete", "inspection_entry")
                               for event in events))
    particle_before_parking = bool(
        commits and seeded and activated
        and min(seeded) <= min(activated) <= commits[0]["sim_s"]
        and all(event["using_particle_pose"] for event in commits)
        and report.get("navigation_localization", {}).get("particle_samples", 0) > 0)
    reverse_moving = any(commits and float(row["sim_s"]) >= commits[-1]["sim_s"]
                         and row["phase"] == "executing_parking" and row["odom_v"]
                         and float(row["odom_v"]) < -0.05 for row, _ in samples)
    checks = {
        ("committed_during_live_exploration" if explore else "committed_on_first_pass"): ordered,
        "markov_seeded_particle_navigation_before_parking": particle_before_parking,
        "recorded_reverse_motion": reverse_moving,
        "parked_inside_reference_bay": (result["status"] == "parked"
                                         and bool(report.get("matched_reference_zones"))),
        "independent_position_and_heading": (
            report.get("world_position_error_m", math.inf) <= settings["final_position_m"]
            and report.get("world_heading_error_deg", math.inf) <= settings["final_yaw_deg"]),
        "stationary_at_finish": still,
        "saved_observed_map": all((run/f"parking_map.{ext}").is_file() for ext in ("pgm", "yaml")),
        "recorded_clearance_without_contact": (not report["reported_chassis_contact"]
                                               and clearance is not None and clearance > 0),
    }
    metrics = {}
    if explore:
        checks["started_without_map_or_route"] = (
            len(start_records) == 1 and start_records[0].get("prior_map") is False
            and start_records[0].get("predefined_route") is False)
        shared_map = start_records and start_records[0].get("policy") == "shared_observed_map"
        checks["used_sensor_generated_survey_path"] = any(
            event["event"] in (("map_plan_requested",) if shared_map else ("local_survey_path", "executing_survey"))
            and (not shared_map or event.get("task") == "survey") for event in events)
        if shared_map:
            checks["started_at_overview_entrance"] = report["started_at_overview_entrance"]
            checks["parked_inside_reference_bay"] = report.get("matched_reference_zones") == ["S1"]
            checks["no_complete_extra_circuit"] = report["route_angular_extent_deg"] < 360.0
            checks["recorded_clearance_without_contact"] &= (
                clearance is not None and clearance >= settings["runtime_clearance_m"])
            checks["clear_of_entire_pedestrian_corridor"] = (
                report["sampled_pedestrian_corridor_clearance_m"] is not None
                and report["sampled_pedestrian_corridor_clearance_m"] > 0)
        commit = commits[0]["sim_s"] if commits else None
        start = starts[0] if starts else None
        trace = [world for row, world in samples if start is not None and float(row["sim_s"]) >= start
                 and (commit is None or float(row["sim_s"]) <= commit)]
        metrics = {
            "time_to_first_parking_commit_s": commit-start if start is not None and commit is not None else None,
            "survey_distance_m": sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(trace, trace[1:])),
            "survey_interruptions": sum(event["event"] == "execution_interrupted"
                                        and event.get("task") == "survey" for event in events),
            "candidate_confirmations": sum(event["event"] == "live_bay_candidate" for event in events),
            "moving_obstacle_rejections": sum(event["event"] == "live_bay_rejected"
                                              and event.get("reason") == "moving_obstacle_in_mouth"
                                              for event in events),
        }
    return {"course_mode": result["course_mode"], "inspection_order": list(dict.fromkeys(
                event["station"] for event in events if event["event"] == "inspection")),
            "inspections": result["inspections"], "parking_station": result.get("parking_station"),
            "first_commit_sim_s": commits[0]["sim_s"] if commits else None,
            **metrics, "checks": checks, "passed": all(checks.values())}


def evaluate(run, project, ground_truth=None, legacy_truth=False, max_truth_age_s=.5):
    truth = json.loads((project/"config/scene_ground_truth.json").read_text())
    result = json.loads((run/"result.json").read_text())
    events = [json.loads(line) for line in (run/"decisions.jsonl").read_text().splitlines()]
    shared_map = any(event.get("policy") == "shared_observed_map" for event in events)
    with (run/"run.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))
    sidecar = Path(ground_truth) if ground_truth is not None else run/"ground_truth.csv"
    if not legacy_truth and (ground_truth is not None or sidecar.exists()):
        rows = align_ground_truth(rows, read_ground_truth(sidecar), max_truth_age_s)
    samples = [(row, pose(row, "world_rear_x", "world_rear_y", "world_heading"))
               for row in rows if row["world_rear_x"] and row["world_rear_y"] and row["world_heading"]]
    if not samples:
        raise ValueError("The recording contains no independent Gazebo poses")
    comparisons = Counter(e["swept_path"] for e in events if e["event"] == "comparison")
    report = {"mission_status": result["status"], "samples_with_gazebo_pose": len(samples),
              "baseline_accepted_attempts": sum(comparisons.values()), "sweep_outcomes": dict(comparisons),
              "braking_guard_samples": sum(row["guard"] == "braking_clearance" for row in rows),
              "reported_chassis_contact": any(row["guard"] == "chassis_contact" for row in rows)
              or result["reason"] == "chassis_contact"}
    first_row, initial_world = samples[0]
    initial_odom = pose(first_row, "odom_x", "odom_y", "odom_heading")
    if shared_map:
        if any(event["event"] == "opening_measured" for event in events):
            report["opening_evidence_by_experiment_case"] = opening_evidence(events, samples, truth)
        spawn = truth["suggested_robot_spawn"]
        x, y, _ = spawn["position_m"]
        heading = spawn["yaw_rad"]
        rear_offset = -truth["robot"]["wheelbase_m"]/2
        rear_x, rear_y = x+rear_offset*math.cos(heading), y+rear_offset*math.sin(heading)
        report["started_at_overview_entrance"] = (
            math.hypot(initial_world.x-rear_x, initial_world.y-rear_y) <= 0.30
            and abs(wrap(initial_world.yaw-heading)) <= 0.12)
    # Evaluation aligns odom to world both at startup and at the accepted
    # parking plan. The first exposes accumulated survey drift and the
    # second measures target error over the parking maneuver itself.
    def world_target(odom, odom_anchor, world_anchor):
        return transform(transform(odom, inverse(origin(odom_anchor))), origin(world_anchor))

    footprint = Footprint.from_robot(truth["robot"])
    center = (footprint.back+footprint.front)/2
    if "target_odom" in result:
        target_odom = Point(*result["target_odom"], 0.0)
        target = world_target(target_odom, initial_odom, initial_world)
        last_row, last = samples[-1]
        report["world_error_from_start_alignment_m"] = math.hypot(last.x-target.x, last.y-target.y)
        report["world_heading_error_from_start_alignment_deg"] = math.degrees(abs(wrap(last.yaw-target.yaw)))
        starts = [e["sim_s"] for e in events if e["event"] == "executing_parking"]
        if starts:
            row, park_start_world = min(samples, key=lambda sample: abs(float(sample[0]["sim_s"])-starts[-1]))
            park_start_odom = pose(row, "odom_x", "odom_y", "odom_heading")
            target = world_target(target_odom, park_start_odom, park_start_world)
        report["world_position_error_m"] = math.hypot(last.x-target.x, last.y-target.y)
        report["world_heading_error_deg"] = math.degrees(abs(wrap(last.yaw-target.yaw)))
        report["final_world_rear_pose"] = origin(last)
        body = (last.x+center*math.cos(last.yaw), last.y+center*math.sin(last.yaw))
        outline = rectangle(body, footprint.front-footprint.back, 2*steering_width(last_row, footprint), last.yaw)
        report["matched_reference_zones"] = []
        for case in truth.get("scenarios", []):
            x0, y0, x1, y1 = case["target_zone_xyxy_m"]
            goal_yaw = math.radians(case["goal_pose_m_deg"][2])
            if (all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in outline)
                    and abs(wrap(last.yaw-goal_yaw)) <= math.radians(10)):
                report["matched_reference_zones"].append(case["id"])
    cars = [bay for bay in truth["bays"] if bay["occupied"] and (shared_map or not bay.get("overview_added"))]
    obstacles = obstacle_polygons(cars)
    if shared_map:
        obstacles.extend(overview_collision_boxes(project))
        (report["sampled_pedestrian_corridor_clearance_m"],
         report["route_angular_extent_deg"]) = exploration_environment_checks(samples, footprint, truth)
    minimum, limiting_object = math.inf, None
    for row, world in samples:
        body = (world.x+center*math.cos(world.yaw), world.y+center*math.sin(world.yaw))
        # Use the straight-ahead envelope for standstill, and conservative
        # wheel envelope at larger measured steering angles.
        width = steering_width(row, footprint)
        shape = rectangle(body, footprint.front-footprint.back, 2*width, world.yaw)
        for name, outline in obstacles:
            clearance = polygon_distance(shape, outline)
            if clearance < minimum:
                minimum, limiting_object = clearance, name
    report["sampled_static_clearance_m"] = minimum if math.isfinite(minimum) else None
    report["limiting_static_object"] = limiting_object
    navigation = evaluate_navigation(samples, events)
    if navigation is not None:
        report["navigation_localization"] = navigation
        phase_sets = {"single_pass": ("single_pass_search",), "explore": ("executing_survey",)}
        phases = phase_sets.get(result.get("course_mode"), ("mapping_loop", "inspection_transit"))
        report["recorded_forward_speed_peaks_m_s"] = {
            phase: max((float(row["odom_v"]) for row in rows if row["phase"] == phase), default=None)
            for phase in phases
        }
    if result.get("course_mode") in ("single_pass", "explore"):
        settings = json.loads((project/"config/parking.json").read_text())
        report["demonstration"] = evaluate_single_pass(run, result, events, samples, report, settings)
    elif "first_lap_completed" in result:
        numbered = result.get("inspection_schema") == "numbered"
        # The original recordings store their scenario identifiers as colour names.
        keys = ("1", "2", "3", "4", "5") if numbered else ("white", "blue", "red", "yellow", "green")
        first, second, third, fourth, final = keys
        lap = next((event for event in events if event["event"] == "lap_one_complete"), None)
        inspections = [event for event in events if event["event"] == "inspection"]
        stations = list(dict.fromkeys(event["station"] for event in inspections))
        if lap:
            _, returned = min(samples, key=lambda sample: abs(float(sample[0]["sim_s"])-lap["sim_s"]))
            home_error = math.hypot(returned.x-initial_world.x, returned.y-initial_world.y)
            home_heading_error = math.degrees(abs(wrap(returned.yaw-initial_world.yaw)))
        else:
            home_error = home_heading_error = None
        parking = [event["sim_s"] for event in events if event["event"] == "executing_parking"]
        report["demonstration"] = {
            "first_lap_completed": result["first_lap_completed"],
            "home_return_error_m": home_error,
            "home_return_heading_error_deg": home_heading_error,
            "first_lap_end_sim_s": lap["sim_s"] if lap else None,
            "inspection_order": stations,
            "inspections": result["inspections"],
            ("scenario_3_motion_updates" if numbered else "red_motion_updates"):
                max((event.get("tracking_updates", 0) for event in inspections
                     if str(event["station"]) == third), default=0),
            "all_parking_attempts_after_first_lap": bool(lap and parking
                                                         and all(t > lap["sim_s"] for t in parking)),
        }
        demonstration = report["demonstration"]
        outcomes = demonstration["inspections"]
        checks = {
            "returned_to_start": bool(result["first_lap_completed"] and home_error is not None
                                      and home_error <= 0.45 and home_heading_error <= 10),
            "saved_first_lap_map": all((run/f"first_lap_map.{ext}").is_file() for ext in ("pgm", "yaml")),
            "ordered_inspections": tuple(map(str, stations)) == keys,
            ("scenario_2_mouth_blocked" if numbered else "blue_mouth_blocked"):
                outcomes.get(second) == "mouth_too_narrow",
            ("scenario_3_motion_observed" if numbered else "red_motion_observed"):
                outcomes.get(third) == "moving_obstacle_in_mouth",
            ("scenario_4_rejected" if numbered else "yellow_rejected"): outcomes.get(fourth) in {
                "no_clear_perpendicular_footprint", "entry_sweep_blocked_or_unobserved",
                "entry_sweep_obstructed", "entry_sweep_failed", "no_feasible_reverse_connection"},
            "parked_only_after_survey": demonstration["all_parking_attempts_after_first_lap"],
            ("parked_inside_scenario_5" if numbered else "parked_inside_green"):
                (result["status"] == "parked" and outcomes.get(final) == "parked"
                 and report.get("matched_reference_zones") == ["S1"]),
            "recorded_clearance_without_contact": (not report["reported_chassis_contact"]
                                                   and minimum > 0 and math.isfinite(minimum)),
        }
        if numbered:
            first_measurement = next((event for event in events if event["event"] == "aperture_measurement"
                                      and event["station"] == 1), {})
            checks["scenario_1_rejected_with_observed_obstruction"] = (
                outcomes.get(first) in {"mouth_too_narrow", "no_clear_perpendicular_footprint",
                                        "entry_sweep_blocked_or_unobserved", "no_feasible_reverse_connection"}
                and any(first_measurement.get(key, 0) > 0 for key in (
                    "mouth_probes_blocked", "occupied_final_poses", "occupied_entry_sweeps")))
            visible = {event["station"] for event in events if event["event"] == "inspection_visualized"
                       and event["label"].startswith("Rejected") and event["body_outlines"] > 0
                       and (event["station"] != 3 or event["tracked_returns"] > 0)}
            checks["scenario_1_and_3_rejection_evidence_displayed"] = {1, 3} <= visible
        else:
            checks["white_bypassed"] = outcomes.get(first) == "bypass"
        if rows and "navigation_source" in rows[0]:
            checks["markov_seeded_particle_navigation"] = bool(
                navigation and navigation["markov_to_particle_handoffs"] > 0
                and navigation["particle_navigation_activations"] > 0
                and navigation["particle_samples"] > 0)
        demonstration["checks"] = checks
        demonstration["passed"] = all(checks.values())
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("--ground-truth", type=Path, help="Independent ground-truth CSV; defaults to the run sidecar")
    parser.add_argument("--legacy-truth", action="store_true", help="Use embedded poses for parity checks on old recordings")
    parser.add_argument("--max-truth-age-s", type=float, default=.5)
    parser.add_argument("--check-demonstration", action="store_true",
                        help="Require a complete, measured entrance demonstration")
    args = parser.parse_args()
    if args.ground_truth and args.legacy_truth:parser.error("Choose independent or legacy truth, not both")
    report = evaluate(args.run_directory, Path(__file__).resolve().parents[1],
                      args.ground_truth, args.legacy_truth, args.max_truth_age_s)
    print(json.dumps(report, indent=2))
    if args.check_demonstration and not report.get("demonstration", {}).get("passed"):
        parser.exit(1, "Entrance demonstration did not pass every recorded check.\n")


if __name__ == "__main__":
    main()
