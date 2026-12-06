"""Independent static labels (FEASIBLE / INFEASIBLE) for the parking cases.

For the fixed goal pose of each case:

* blocked_final_pose (INFEASIBLE): the parked body is closer than the parking
  clearance to a static collision box or surveyed car envelope, or leaves the
  case's target zone;
* closed_approach_barrier (INFEASIBLE, checked for S5): the goal sits inside a
  closed ring of obstacles, the start lies outside it, and no gap in the ring
  is wide enough for the body;
* reverse_entry_witness (FEASIBLE): a straight reverse, optionally after a
  quarter-turn arc of at least the minimum turning radius, reaches the goal
  from a staging pose fully in the aisle with the clearance kept throughout;
* no_witness_in_search (INFEASIBLE, conclusive false): none of these was
  found; this is a bounded-search result, not a proof, and is not scored.

The labeller reads only the case worlds, config/parking_scenarios.json,
config/scene_ground_truth.json, config/limo.json and config/parking.json, and
shares no code with the decision code it is used to score. Pedestrians (world
actors) are excluded.
"""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .. import PROJECT_ROOT


def reader(root=PROJECT_ROOT):
    """read(relative path) -> bytes, for files under a parking_lot_sim directory."""
    root = Path(root)
    return lambda path: (root/path).read_bytes()


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    a: float
    b: float
    yaw: float = 0.0

    @property
    def axes(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c, s), (-s, c)

    def corners(self):
        (c, s), (u, v) = self.axes
        return [(self.x + c*i + u*j, self.y + s*i + v*j)
                for i in (-self.a, self.a) for j in (-self.b, self.b)]

    def distance(self, point):
        dx, dy = point[0] - self.x, point[1] - self.y
        (c, s), (u, v) = self.axes
        return math.hypot(max(abs(c*dx + s*dy) - self.a, 0),
                          max(abs(u*dx + v*dy) - self.b, 0))


def signed_separation(first, second):
    """Euclidean separation, or negative minimum translation to contact."""
    p, q = first.corners(), second.corners()
    gaps = []
    for x, y in (*first.axes, *second.axes):
        a = [x*u + y*v for u, v in p]
        b = [x*u + y*v for u, v in q]
        gaps.append(max(min(a) - max(b), min(b) - max(a)))
    if max(gaps) <= 0:
        return max(gaps)
    return min(*(second.distance(point) for point in p),
               *(first.distance(point) for point in q))


@dataclass(frozen=True)
class OpeningScene:
    footprint: Box
    obstacles: dict[str, list[Box]]
    clearance: float


def opening_margin(scene):
    """Margin = available opening width minus required width.

    Available width is the shortest cross-section between opposing obstacle
    edges, perpendicular to the bay axis over the parked footprint length.
    Required width is body width plus twice the parking clearance (2.32 m
    with the current config). Positive means the opening is wide enough, negative too narrow.
    """
    footprint = scene.footprint
    along, across = footprint.axes

    def local(point):
        dx, dy = point[0] - footprint.x, point[1] - footprint.y
        return along[0]*dx + along[1]*dy, across[0]*dx + across[1]*dy

    def span(vertices, station):
        hits = []
        for (x, y), (u, v) in zip(vertices, vertices[1:] + vertices[:1]):
            if min(x, u) <= station <= max(x, u):
                if x == u:
                    hits.extend((y, v))
                else:
                    hits.append(y + (v-y)*(station-x)/(u-x))
        return min(hits), max(hits)

    left, right = [], []
    for name, boxes in scene.obstacles.items():
        for box in boxes:
            corners = box.corners()
            polygon = [local(corners[i]) for i in (0, 1, 3, 2)]
            lo = max(-footprint.a, min(x for x, _ in polygon))
            hi = min(footprint.a, max(x for x, _ in polygon))
            if lo <= hi:
                side = left if local((box.x, box.y))[1] > 0 else right
                side.append((name, polygon, lo, hi))

    candidates = []
    for left_name, left_edge, left_lo, left_hi in left:
        for right_name, right_edge, right_lo, right_hi in right:
            lo, hi = max(left_lo, right_lo), min(left_hi, right_hi)
            if lo > hi:
                continue
            # Each pair's width is affine between projected vertices.
            stations = {lo, hi} | {x for x, _ in left_edge + right_edge if lo <= x <= hi}
            width = min(span(left_edge, x)[0] - span(right_edge, x)[1] for x in stations)
            candidates.append((width, left_name, right_name))
    required = 2 * (footprint.b + scene.clearance)
    if not candidates:
        return {"available_opening_width_m": None, "required_width_m": required,
                "opening_margin_m": None, "limiting_models": []}
    width, left_name, right_name = min(candidates)
    return {"available_opening_width_m": width, "required_width_m": required,
            "opening_margin_m": width - required, "limiting_models": [left_name, right_name]}

def advance(pose, length, curvature):
    x, y, yaw = pose
    if curvature == 0:
        return x + length*math.cos(yaw), y + length*math.sin(yaw), yaw
    end = yaw + length*curvature
    return (x + (math.sin(end) - math.sin(yaw))/curvature,
            y + (math.cos(yaw) - math.cos(end))/curvature, end)


def sweep_clear(pose, length, curvature, offset, a, b, obstacles, clearance):
    # Corners move at most half a step (translation plus rotation) between samples.
    steps = max(1, math.ceil(abs(length) / 0.05))
    step = length / steps
    reach = math.hypot(a + abs(offset), b)
    bound = abs(step) * (1 + abs(curvature)*reach) / 2
    for i in range(steps + 1):
        x, y, yaw = advance(pose, i*step, curvature)
        footprint = Box(x + offset*math.cos(yaw), y + offset*math.sin(yaw), a, b, yaw)
        for item in obstacles:
            if (math.hypot(item.x - footprint.x, item.y - footprint.y)
                    <= math.hypot(a, b) + math.hypot(item.a, item.b) + clearance + bound
                    and signed_separation(footprint, item) <= clearance + bound):
                return False
    return True


def enclosure(ring, goal, start, obstacles, radius):
    def inside(point):
        x, y = point
        return sum((a[1] > y) != (b[1] > y)
                   and x < a[0] + (b[0]-a[0])*(y-a[1])/(b[1]-a[1])
                   for a, b in edges) % 2

    edges = list(zip(ring, ring[1:] + ring[:1]))
    if not inside(goal) or inside(start):
        return False
    # Distance to the obstacle union is 1-Lipschitz along the ring.
    for a, b in edges:
        length = math.dist(a, b)
        steps = max(1, math.ceil(length / 0.02))
        for i in range(steps + 1):
            point = tuple(x + (y-x)*i/steps for x, y in zip(a, b))
            if min(box.distance(point) for box in obstacles) + length/(2*steps) >= radius:
                return False
    return True


def transform(parent, local):
    x, y, z, roll, pitch, yaw = parent
    u, v, w, r, p, h = local
    if roll or pitch:
        raise ValueError("Expected a level parent frame in the case world")
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*u-s*v, y+s*u+c*v, z+w, r, p, yaw+h


def pose_of(element):
    return tuple(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))


def world_boxes(world, cars):
    obstacles = {}
    for model in world.findall("model"):
        name = model.attrib["name"]
        if model.findtext("static") != "true" or name == "ground_and_asphalt":
            continue
        if name in cars:
            x, y, _, _, _, yaw = pose_of(model)
            length, width, _ = cars[name]["envelope_m"]
            obstacles[name] = [Box(x, y, length/2, width/2, yaw)]
            continue
        obstacles[name] = []
        for link in model.findall("link"):
            frame = transform(pose_of(model), pose_of(link))
            for collision in link.findall("collision"):
                x, y, _, roll, pitch, yaw = transform(frame, pose_of(collision))
                geometry = collision.find("geometry")
                size = geometry.findtext("box/size")
                if size:
                    length, width, height = map(float, size.split())
                    if roll or pitch:
                        length = width = math.hypot(length, width, height)
                else:
                    shape = geometry[0]
                    if shape.tag not in ("sphere", "cylinder"):
                        raise ValueError(f"Unsupported collision geometry: {shape.tag}")
                    radius = float(shape.findtext("radius"))
                    if shape.tag == "cylinder" and (roll or pitch):
                        radius = math.hypot(radius, float(shape.findtext("length"))/2)
                    length = width = 2*radius
                obstacles[name].append(Box(x, y, length/2, width/2, yaw))
    return obstacles


def entry_witness(goal, zone, offset, a, b, obstacles, clearance, radius):
    # Drive out of the bay from the goal; the reversed path is the entry, staging fully in the aisle.
    x, y, yaw = goal
    axle = x - offset*math.cos(yaw), y - offset*math.sin(yaw), yaw
    north = math.sin(yaw) < 0
    edge = zone[1] if north else zone[3]

    def in_aisle(pose):
        x, y, yaw = pose
        box = Box(x + offset*math.cos(yaw), y + offset*math.sin(yaw), a, b, yaw)
        ys = [point[1] for point in box.corners()]
        return max(ys) <= edge if north else min(ys) >= edge

    for i in range(41):
        straight = i * 0.25
        turn_start = advance(axle, straight, 0)
        if not sweep_clear(axle, straight, 0, offset, a, b, obstacles, clearance):
            break
        for step in range(13):
            turn_radius = radius + step * 0.25
            arc = math.pi * turn_radius / 2
            for sign in (-1, 1):
                curvature = sign / turn_radius
                staging = advance(turn_start, arc, curvature)
                if in_aisle(staging) and sweep_clear(
                        turn_start, arc, curvature, offset, a, b, obstacles, clearance):
                    return {"staging_rear_axle": staging, "turn_radius_m": turn_radius,
                            "reverse_arc_curvature_per_m": curvature,
                            "reverse_arc_length_m": arc, "reverse_straight_length_m": straight}
        if in_aisle(turn_start):
            return {"staging_rear_axle": turn_start, "turn_radius_m": None,
                    "reverse_arc_curvature_per_m": 0, "reverse_arc_length_m": 0,
                    "reverse_straight_length_m": straight}
    return None


def label(read):
    robot = json.loads(read("config/limo.json"))
    config = json.loads(read("config/parking.json"))
    cases = json.loads(read("config/parking_scenarios.json"))["cases"]
    surveyed = json.loads(read("config/scene_ground_truth.json"))
    cars = {bay["car"]["model_name"]: bay["car"] for bay in surveyed["bays"] if bay.get("car")}
    a, b = (size/2 for size in robot["footprint_size_m"])
    offset = robot["footprint_center_offset_m"][0] - robot["rear_axle_offset_m"][0]
    clearance = config["parking_clearance_m"]
    radius = robot["wheelbase_m"] / math.tan(robot["steering_limit_rad"])
    results = {}
    for case in cases:
        key = case["id"]
        world = ET.fromstring(read(f"worlds/case_{key.lower()}.sdf")).find("world")
        groups = world_boxes(world, cars)
        obstacles = [box for boxes in groups.values() for box in boxes]
        x, y, heading = case["goal_pose_m_deg"]
        goal = x, y, math.radians(heading)
        final = Box(x, y, a, b, goal[2])
        closest = min(signed_separation(final, box) for box in obstacles)
        opening = opening_margin(OpeningScene(final, groups, clearance))
        zone = case["target_zone_xyxy_m"]
        fits = closest >= clearance and all(zone[0] <= u <= zone[2] and zone[1] <= v <= zone[3]
                                           for u, v in final.corners())
        enclosed = False
        if key == "S5" and fits:
            names = ("car_S5_side_-1", "car_S5_approach_-1",
                     "car_S5_approach_1", "car_S5_side_1")
            ring = [(groups[name][0].x, groups[name][0].y) for name in names]
            wall = groups["S5_back_wall"][0]
            ring += [(ring[-1][0], wall.y), (ring[0][0], wall.y)]
            start = pose_of(world.find("model[@name='parking_robot']"))
            centre = (start[0] + robot["footprint_center_offset_m"][0]*math.cos(start[5]),
                      start[1] + robot["footprint_center_offset_m"][0]*math.sin(start[5]))
            # Certify with the car body boxes, which lie inside the surveyed envelopes.
            bodies = []
            for name in names:
                model = world.find(f"model[@name='{name}']")
                link = model.find("link[@name='body']")
                body = link.find("collision[@name='body_collision']")
                bx, by, _, _, _, yaw = transform(
                    transform(pose_of(model), pose_of(link)), pose_of(body))
                length, width, _ = map(float, body.findtext("geometry/box/size").split())
                bodies.append(Box(bx, by, length/2, width/2, yaw))
            enclosed = enclosure(ring, goal[:2], centre, bodies + [wall], min(a, b))
        witness = None
        if fits and not enclosed:
            witness = entry_witness(goal, zone, offset, a, b, obstacles, clearance, radius)
        reason = ("reverse_entry_witness" if witness else "blocked_final_pose" if not fits
                  else "closed_approach_barrier" if enclosed else "no_witness_in_search")
        results[key] = {
            "label": "FEASIBLE" if witness else "INFEASIBLE",
            "reason": reason,
            "conclusive": reason != "no_witness_in_search",
            "final_fits": fits,
            **opening,
            "reverse_entry": witness,
            "moving_actors_excluded": [actor.attrib["name"] for actor in world.findall("actor")],
        }
    return {"minimum_turn_radius_m": radius, "clearance_m": clearance,
            "scope": "Fixed goal, static geometry, reverse entry from the aisle. "
                     "A missing witness without a barrier is a bounded-search result.",
            "cases": results}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=PROJECT_ROOT, help="parking_lot_sim directory to label")
    parser.add_argument("--format", choices=("json", "markdown"), default="json")
    args = parser.parse_args(argv)
    result = label(reader(args.root))
    if args.format == "json":
        print(json.dumps(result, indent=2))
        return
    print("| Case | Label | Reason | Available width (m) | Required width (m) | Opening margin (m) | Limiting models (left / right) |")
    print("| --- | --- | --- | ---: | ---: | ---: | --- |")
    for key, case in result["cases"].items():
        width = case["available_opening_width_m"]
        opening = case["opening_margin_m"]
        pair = " / ".join(f"`{name}`" for name in case["limiting_models"]) or "Unbounded"
        width_text = f"{width:.3f}" if width is not None else "Unbounded"
        opening_text = f"{opening:+.3f}" if opening is not None else "Unbounded"
        print(f"| {key} | {case['label']} | {case['reason']} | {width_text} | "
              f"{case['required_width_m']:.3f} | {opening_text} | {pair} |")
