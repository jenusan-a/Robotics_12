"""WP1: generate a parameterised, unmarked parking scene for Gazebo, plus its ground truth.

Layout (world frame, metres):
    * The aisle runs along +x; its centre line is y = 0. The robot spawns on it.
    * Right row (y < 0) and left row (y > 0) of parked vehicles, each vehicle one
      box, parked perpendicular with its front facing the aisle.
    * One opening of ``opening_width_m`` in the right row.
    * Optional obstacle across the aisle from the opening that protrudes into the
      aisle; ``throat_width_m`` is the clear distance from the right row's front
      line to that obstacle (restricted turning room, used from E2 on).
    * Walls behind both rows and at both ends of the aisle.

Outputs, in --output-dir:
    world.sdf           the Gazebo world (robot included)
    ground_truth.json   EVALUATION ONLY: obstacles, reference parking pose, label.
                        Only the WP4 evaluator may read it.
"""

import argparse
import json
import math
import random
from pathlib import Path

from ..common.config import config_path, load_config, load_parameter_file
from .robot_model import WHEELBASE, add_robot, geometry_from_rear_axle
from .scene_geometry import overlaps, rectangle
from .world_builder import Builder

CAR_COLOUR = "0.55 0.58 0.62 1"
WALL_COLOUR = "0.55 0.54 0.49 1"
OBSTACLE_COLOUR = "0.66 0.08 0.07 1"


def scenario_file(name):
    path = Path(name)
    return path if path.exists() else config_path(f"scenarios/{name}.json")


def layout_obstacles(p):
    """All static obstacles as dicts {name, kind, centre [x, y], size [length_x, width_y, height], yaw}."""
    obstacles = []
    car_length, car_width, car_height = p["car_size_m"]
    half_aisle = p["aisle_width_m"] / 2
    pitch = car_width + p["car_side_gap_m"]

    def car(name, x, side, size=None, front_offset=0.0, yaw_deg=0.0):
        """Perpendicular car centred at x along the aisle; its length runs across the aisle (along y).

        front_offset > 0 moves the car towards the aisle (its front protrudes past the row
        front line); yaw_deg turns it about its centre (see the flank parameters).
        """
        length, width, height = size or (car_length, car_width, car_height)
        y = side * (half_aisle - front_offset + length / 2)
        obstacles.append({"name": name, "kind": "vehicle", "centre": [x, y],
                          "size": [width, length, height], "yaw": math.radians(yaw_deg)})

    # Right row: cars, the opening, more cars. The two cars beside the opening ("flanks")
    # may differ from the rest: another size, a forward offset (protruding into the aisle)
    # and an inward angle (front turned towards the opening). A positive inward angle turns
    # the car before the opening clockwise and the car after it anticlockwise (seen from above),
    # so both fronts lean into the opening.
    before_size = p["flank_before_size_m"] or p["car_size_m"]
    after_size = p["flank_after_size_m"] or p["car_size_m"]
    x = p["first_car_along_m"] + car_width / 2
    for i in range(p["cars_before_opening"]):
        flank = i == p["cars_before_opening"] - 1
        if flank:
            x += (before_size[1] - car_width) / 2            # keep the side gap with a wider flank
            car(f"right_car_{i}", x, -1, before_size, p["flank_before_front_offset_m"],
                -p["flank_inward_angle_deg"])
            opening_start = x + before_size[1] / 2
        else:
            car(f"right_car_{i}", x, -1)
            x += pitch
    opening_end = opening_start + p["opening_width_m"]
    x = opening_end + after_size[1] / 2
    car(f"right_car_{p['cars_before_opening']}", x, -1, after_size, p["flank_after_front_offset_m"],
        p["flank_inward_angle_deg"])
    x += after_size[1] / 2 + p["car_side_gap_m"] + car_width / 2
    for i in range(1, p["cars_after_opening"]):
        car(f"right_car_{p['cars_before_opening'] + i}", x, -1)
        x += pitch
    row_end = x - pitch + car_width / 2

    # Left row: continuous cars along the same stretch.
    x = p["first_car_along_m"] + car_width / 2
    i = 0
    while x - car_width / 2 < row_end:      # cover the whole right row
        car(f"left_car_{i}", x, +1)
        x += pitch
        i += 1
    left_end = x - pitch + car_width / 2

    # Walls: behind each row and across both ends of the aisle.
    wall_y = half_aisle + car_length + p["wall_setback_m"] + p["wall_thickness_m"] / 2
    x0 = p["aisle_start_wall_x_m"]
    x1 = max(row_end, left_end) + p["end_wall_gap_m"] + p["wall_thickness_m"] / 2
    height, t = p["wall_height_m"], p["wall_thickness_m"]
    for side, name in ((-1, "wall_right"), (1, "wall_left")):
        obstacles.append({"name": name, "kind": "wall", "centre": [(x0 + x1) / 2, side * wall_y],
                          "size": [x1 - x0, t, height], "yaw": 0.0})
    for x, name in ((x0, "wall_start"), (x1, "wall_end")):
        obstacles.append({"name": name, "kind": "wall", "centre": [x, 0.0],
                          "size": [t, 2 * wall_y + t, height], "yaw": 0.0})

    # Optional obstacle across the aisle from the opening (restricted turning room).
    # Its face is throat_width_m from the right row's front line. A null length means it
    # runs the whole aisle between the end walls, i.e. a narrow lane.
    if p.get("throat_width_m") is not None:
        face_y = -half_aisle + p["throat_width_m"]
        back_y = face_y + p["throat_obstacle_depth_m"]        # must stay clear of the left row
        if p["throat_obstacle_length_m"] is None:
            start_x, end_x = x0 + t / 2, x1 - t / 2
        else:
            centre_x = (opening_start + opening_end) / 2 + p["throat_obstacle_offset_m"]
            start_x = centre_x - p["throat_obstacle_length_m"] / 2
            end_x = centre_x + p["throat_obstacle_length_m"] / 2
        obstacles.append({"name": "throat_obstacle", "kind": "obstacle",
                          "centre": [(start_x + end_x) / 2, (face_y + back_y) / 2],
                          "size": [end_x - start_x, back_y - face_y, car_height], "yaw": 0.0})
    return obstacles, (opening_start, opening_end)


def reference_parking_pose(p, opening):
    """Ideal rear-axle pose in the opening: centred, perpendicular, front set back from the row front."""
    geometry = geometry_from_rear_axle()
    depth = p["aisle_width_m"] / 2 + p["reference_front_setback_m"] + geometry["body_front_m"]
    return [(opening[0] + opening[1]) / 2, -depth, math.pi / 2]


def check_no_overlaps(obstacles):
    boxes = [(o["name"], rectangle(o["centre"], o["size"][0], o["size"][1], o["yaw"]))
             for o in obstacles if o["kind"] != "wall"]
    for i, (name_a, a) in enumerate(boxes):
        for name_b, b in boxes[i + 1:]:
            if overlaps(a, b):
                raise ValueError(f"scene obstacles overlap: {name_a} and {name_b}")


def jittered_spawn(spawn, seed, jitter):
    """Start pose moved by a seeded, uniformly random offset (repeated Tier 2 trials)."""
    rng = random.Random(seed)
    along, lateral, yaw_deg = jitter
    x, y, yaw = spawn
    return [round(x + rng.uniform(-along, along), 4), round(y + rng.uniform(-lateral, lateral), 4),
            round(yaw + math.radians(rng.uniform(-yaw_deg, yaw_deg)), 5)]


def generate(scenario, output_dir, seed=None):
    """Write world.sdf and ground_truth.json. With a seed, the start pose is jittered
    by config/experiments.json tier2_spawn_jitter (the same seed gives the same start)."""
    p = load_parameter_file(scenario_file(scenario))
    if seed is not None:
        p["robot_spawn_rear_axle_m_rad"] = jittered_spawn(p["robot_spawn_rear_axle_m_rad"], seed,
                                                          load_config("experiments")["tier2_spawn_jitter"])
    obstacles, opening = layout_obstacles(p)
    check_no_overlaps(obstacles)
    builder = Builder(p["world_name"], p["physics_step_s"])
    ground = builder.model("ground")
    builder.box(ground, "ground", (200, 200, 0.2), (0, 0, -0.1), "0.25 0.27 0.29 1")
    colours = {"vehicle": CAR_COLOUR, "wall": WALL_COLOUR, "obstacle": OBSTACLE_COLOUR}
    for o in obstacles:
        link = builder.model(o["name"], (o["centre"][0], o["centre"][1], 0.0), o["yaw"])
        builder.box(link, "box", o["size"], (0, 0, o["size"][2] / 2), colours[o["kind"]])
    spawn = p["robot_spawn_rear_axle_m_rad"]
    # The model origin is midway between the axles, half a wheelbase ahead of the rear axle.
    model_x = spawn[0] + WHEELBASE / 2 * math.cos(spawn[2])
    model_y = spawn[1] + WHEELBASE / 2 * math.sin(spawn[2])
    add_robot(builder, model_x, model_y, spawn[2])
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    builder.write(output_dir / "world.sdf")
    truth = {
        "purpose": "Simulator ground truth for EVALUATION ONLY. Never an input to mapping, decisions or control.",
        "scenario": p["scenario_name"],
        "world_name": p["world_name"],
        "expected_decision": p["expected_decision"],
        "expected_decision_source": "scenario design intent; to be confirmed by independent geometry and motion checks",
        "opening_along_m": [round(opening[0], 4), round(opening[1], 4)],
        "opening_width_m": p["opening_width_m"],
        "throat_width_m": p.get("throat_width_m"),
        "aisle_width_m": p["aisle_width_m"],
        "row_front_lateral_m": -p["aisle_width_m"] / 2,
        "robot_spawn_rear_axle": spawn,
        "spawn_seed": seed,
        "reference_parking_pose_rear_axle": [round(v, 4) for v in reference_parking_pose(p, opening)],
        "robot_geometry": geometry_from_rear_axle(),
        "obstacles": obstacles,
    }
    (output_dir / "ground_truth.json").write_text(json.dumps(truth, indent=2) + "\n", encoding="utf-8")
    return truth


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", required=True, help="scenario name in config/scenarios or a JSON path")
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--seed", type=int, default=None, help="jitter the start pose with this seed (Tier 2)")
    args = parser.parse_args()
    truth = generate(args.scenario, args.output_dir, args.seed)
    print(f"Generated {truth['scenario']}: {len(truth['obstacles'])} obstacles, "
          f"opening {truth['opening_width_m']} m -> {args.output_dir}")


if __name__ == "__main__":
    main()
