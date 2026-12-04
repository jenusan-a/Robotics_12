"""Exact v0.7.4 case inputs and synthetic boundary variants (no ROS imports)."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import reference_labels as ref

VARIANTS = {"B1": ("S3", 2.56), "B2": ("S3", 2.44), "B3": ("S3", 2.20),
            "B4": ("S5", 2.56), "B5": ("S5", 2.20)}
PREFIX = "LIMO_Autonomous_Parking/parking_lot_sim/"


def load_scenes(archive):
    """Translate only the two opposing models, using their surveyed envelope."""
    def read(path):
        return archive.read(PREFIX + path)
    config = json.loads(read("config/parking_scenarios.json"))
    default = {case["id"]: case for case in config["cases"]}
    surveyed = json.loads(read("config/scene_ground_truth.json"))
    cars = {bay["car"]["model_name"]: bay["car"] for bay in surveyed["bays"] if bay.get("car")}
    scenes, worlds = {}, {}
    for key in (*default, *VARIANTS):
        source, width = VARIANTS.get(key, (key, None))
        case = dict(default[source], id=key)
        world = ET.fromstring(read(f"worlds/case_{source.lower()}.sdf"))
        if width is not None:
            x = case["goal_pose_m_deg"][0]
            groups = ref.world_boxes(world.find("world"), cars)
            stem = "car_S3_" if source == "S3" else "car_S5_approach_"
            names = (stem + "-1", stem + "1")
            for direction, name in zip((-1, 1), names):
                model = world.find(f"world/model[@name='{name}']")
                pos = model.find("pose")
                values = list(ref.pose_of(model))
                box = groups[name][0]
                half_x = max(abs(u - box.x) for u, _ in box.corners())
                values[0] = x + direction * (width / 2 + half_x)
                pos.text = " ".join(map(str, values))
            if source == "S3":
                zone = case["target_zone_xyxy_m"]
                case["target_zone_xyxy_m"] = [x - width / 2, zone[1], x + width / 2, zone[3]]
                case["opening_width_m"] = width
            else:
                case["approach_throat_m"] = width
        scenes[key] = case
        worlds[key] = world

    def case_read(path):
        if path == "config/parking_scenarios.json":
            return json.dumps(dict(config, cases=list(scenes.values())))
        if path.startswith("worlds/case_"):
            key = Path(path).stem.removeprefix("case_").upper()
            return ET.tostring(worlds[key])
        return read(path)

    labels = ref.label(case_read)
    for key in ("B4", "B5"):
        groups = ref.world_boxes(worlds[key].find("world"), cars)
        left, right = (groups[f"car_S5_approach_{side}"][0] for side in (-1, 1))
        width = min(x for x, _ in right.corners()) - max(x for x, _ in left.corners())
        report = labels["cases"][key]
        report["approach_width_m"] = width
        report["approach_width_margin_m"] = width - report["required_width_m"]
        if not report["conclusive"] and report["approach_width_margin_m"] < 0:
            # Same closed-ring certificate as the labeller, using surveyed
            # envelopes as the static obstacles and dilating by clearance.
            names = ["car_S5_side_-1", "car_S5_approach_-1",
                     "car_S5_approach_1", "car_S5_side_1"]
            ring = [(groups[name][0].x, groups[name][0].y) for name in names]
            wall = groups["S5_back_wall"][0]
            ring += [(ring[-1][0], wall.y), (ring[0][0], wall.y)]
            start = scenes[key]["spawn_pose_m_deg"][:2]
            goal = scenes[key]["goal_pose_m_deg"][:2]
            radius = report["required_width_m"] / 2
            if ref.enclosure(ring, goal, start, [groups[n][0] for n in names] + [wall], radius):
                report.update(reason="closed_approach_with_clearance", conclusive=True)

    return (scenes, worlds, cars, labels, json.loads(read("config/limo.json")),
            json.loads(read("config/parking.json")))


if __name__ == "__main__":
    with ZipFile(ref.RELEASE) as archive:
        print(json.dumps(load_scenes(archive)[3], indent=2))
