"""Check explicit static parking witnesses; no changes to reference labels.

Run from parking_lot_sim:
  python3 -m unittest discover -s tests -p test_staging_reachability_audit.py -v
Print the complete measured audit:
  python3 tests/test_staging_reachability_audit.py --report
"""
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from offline_geometry import load_scenes, ZipFile
import reference_labels as ref


# Signed rear-axle distance (metres) and signed curvature (inverse metres).
# Candidate paths from a bounded, bidirectional-motion lattice search.
ROUTES = {'B1': [[-6.06514897688964, 0.258987261941988],
        [6.570578058297109, -0.258987261941988],
        [1.01085816281494, -0.129493630970994],
        [2.02171632562988, 0.129493630970994],
        [-4.93055028801756, 0.0],
        [3.87995051243325, -0.258987261941988],
        [3.87995051243325, 0.258987261941988]],
 'B2': [[-6.06514897688964, 0.258987261941988],
        [6.570578058297109, -0.258987261941988],
        [1.01085816281494, -0.129493630970994],
        [1.01085816281494, 0.258987261941988],
        [-4.60443692647704, 0.0],
        [3.80938233142601, -0.258987261941988],
        [3.80938233142601, 0.258987261941988]],
 'B4': [[1.01085816281494, -0.129493630970994],
        [1.01085816281494, 0.129493630970994],
        [1.01085816281494, 0.258987261941988],
        [-3.03257448844482, -0.258987261941988],
        [1.01085816281494, 0.258987261941988],
        [-1.01085816281494, -0.258987261941988],
        [0.171992530736159, -0.258987261941988],
        [0.171992530736159, 0.258987261941988],
        [-1.73755163143647, 0.0]]}

def quarter_turn_width(radius, rear, front, half_width, direction, clearance):
    """Exact y extrema of the four body corners over a single 90-degree arc."""
    if direction not in (-1, 1):
        raise ValueError("direction must be +1 (forward) or -1 (reverse)")
    ordinates = []
    for u in (rear, front):
        for v in (-half_width, half_width):
            coefficient = v - direction * radius
            critical = math.atan2(u, coefficient)
            angles = [0, math.pi / 2]
            angles.extend(angle for angle in (critical, critical + math.pi, critical - math.pi)
                          if 0 < angle < math.pi / 2)
            ordinates.extend(direction * radius + coefficient * math.cos(t) + u * math.sin(t)
                             for t in angles)
    return max(ordinates) - min(ordinates) + 2 * clearance


def certify(start, expected, actions, boxes, a, b, offset, radius, clearance=0.10):
    """Bound continuous clearance from samples at no more than 0.02 m apart."""
    p = start
    min_sample = min_bound = math.inf
    endpoints = []
    reach = math.hypot(a + abs(offset), b)
    for distance, curvature in actions:
        if abs(curvature) > 1 / radius + 1e-10:
            raise ValueError("steering limit exceeded")
        n = max(1, math.ceil(abs(distance) / 0.02))
        step = distance / n
        # A body point moves by at most translation plus rotating about axle.
        travel_bound = abs(step) * (1 + abs(curvature) * reach) / 2
        for i in range(n + 1):
            x, y, yaw = ref.advance(p, i * step, curvature)
            body = ref.Box(x + offset * math.cos(yaw), y + offset * math.sin(yaw), a, b, yaw)
            for box in boxes:
                lower = math.hypot(box.x - body.x, box.y - body.y) - math.hypot(a, b) - math.hypot(box.a, box.b)
                if lower - travel_bound >= min_bound and lower >= min_sample:
                    continue
                measured = ref.signed_separation(body, box)
                min_sample = min(min_sample, measured)
                min_bound = min(min_bound, measured - travel_bound)
                if min_bound <= clearance:
                    raise ValueError("required clearance not certified")
        p = ref.advance(p, distance, curvature)
        endpoints.append([distance, curvature, p[0], p[1], math.degrees(math.remainder(p[2], 2 * math.pi))])
    if not math.isclose(math.dist(p[:2], expected[:2]), 0.0, abs_tol=1e-7) or not math.isclose(
            math.remainder(p[2] - expected[2], 2 * math.pi), 0.0, abs_tol=1e-7):
        raise ValueError("endpoint does not match")
    return {"distance_m": sum(abs(d) for d, _ in actions),
            "min_sample_m": min_sample, "continuous_lower_bound_m": min_bound,
            "endpoints": endpoints}


def audit():
    with ZipFile(ref.RELEASE) as archive:
        scenes, worlds, cars, labels, robot, _ = load_scenes(archive)
    radius = labels["minimum_turn_radius_m"]
    a, b = (dimension / 2 for dimension in robot["footprint_size_m"])
    offset = robot["footprint_center_offset_m"][0] - robot["rear_axle_offset_m"][0]
    report = {"vehicle": {"length_m": 2*a, "width_m": 2*b, "body_center_ahead_of_axle_m": offset,
                          "radius_m": radius, "clearance_m": 0.10}, "cases": {}}
    for name, route in ROUTES.items():
        x, y, yaw_degrees = scenes[name]["spawn_pose_m_deg"]
        yaw = math.radians(yaw_degrees)
        axle = robot["rear_axle_offset_m"][0]
        start = (x + axle * math.cos(yaw), y + axle * math.sin(yaw), yaw)
        world = worlds[name].find("world")
        groups = ref.world_boxes(world, cars)
        boxes = [box for group in groups.values() for box in group]
        witness = labels["cases"][name]["reverse_entry"]
        staging = witness["staging_rear_axle"]
        entry = [(-witness["reverse_arc_length_m"], witness["reverse_arc_curvature_per_m"]),
                 (-witness["reverse_straight_length_m"], 0)]
        entry = [segment for segment in entry if segment[0]]
        gx, gy, heading_degrees = scenes[name]["goal_pose_m_deg"]
        heading = math.radians(heading_degrees)
        goal = gx - offset * math.cos(heading), gy - offset * math.sin(heading), heading
        report["cases"][name] = {
            "start": start, "staging": staging, "target_axle": goal,
            "to_staging": certify(start, staging, route, boxes, a, b, offset, radius),
            "into_bay": certify(staging, goal, entry, boxes, a, b, offset, radius),
        }
        if name == "B4":
            south = ("car_S5_approach_-1", "car_S5_approach_1")
            # Strip spanning the outside edges of both B4 approach cars.
            approach = [point for model in south for box in groups[model] for point in box.corners()]
            xs, ys = zip(*approach)
            xlo, xhi, south_edge = min(xs), max(xs), max(ys)
            north = []
            for model, obstacles in groups.items():
                for box in obstacles:
                    px, py = zip(*box.corners())
                    if max(px) >= xlo and min(px) <= xhi and min(py) > south_edge and box.y > -7 and box.y < 0:
                        north.append((min(py), model))
            north_edge, limiting = min(north)
            report["aisle"] = {
                "span_x_m": [xlo, xhi], "south_edge_y_m": south_edge, "south_models": south,
                "north_edge_y_m": north_edge, "north_limiting_model": limiting,
                "available_strip_m": north_edge - south_edge,
                "forward_turn_m": quarter_turn_width(radius, offset-a, offset+a, b, 1, 0.10),
                "reverse_turn_m": quarter_turn_width(radius, offset-a, offset+a, b, -1, 0.10),
                "nearby_geometry": {n: [vars(box) for box in groups[n]]
                                    for n in (*south, limiting, "car_S5_side_-1",
                                              "car_S5_side_1", "S5_back_wall")},
            }
    return report


class StagingReachability(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = audit()

    def test_all_routes_and_entries_have_certified_clearance(self):
        for case, audit_result in self.report["cases"].items():
            with self.subTest(case=case):
                for leg in ("to_staging", "into_bay"):
                    self.assertGreater(audit_result[leg]["continuous_lower_bound_m"], 0.10)

    def test_clearance_steering_and_endpoint_failures(self):
        geometry = (0.5, 0.5, 0.0, 4.0)
        with self.assertRaisesRegex(ValueError, "clearance"):
            certify((0,0,0), (2,0,0), [(2,0)], [ref.Box(1,0,0.1,0.1)], *geometry)
        with self.assertRaisesRegex(ValueError, "steering"):
            certify((0,0,0), (0,0,0), [(1,1)], [], *geometry)
        with self.assertRaisesRegex(ValueError, "endpoint"):
            certify((0,0,0), (3,0,0), [(2,0)], [], *geometry)

    def test_single_quarter_turn_does_not_fit_the_b4_strip(self):
        aisle = self.report["aisle"]
        self.assertAlmostEqual(aisle["available_strip_m"], 4.0665, delta=0.02)
        self.assertGreater(aisle["forward_turn_m"], aisle["available_strip_m"])
        self.assertGreater(aisle["reverse_turn_m"], aisle["available_strip_m"])

    def test_quarter_turn_width_for_point_robot(self):
        self.assertAlmostEqual(quarter_turn_width(4, 0, 0, 0, 1, 0.1), 4.2)
        self.assertAlmostEqual(quarter_turn_width(4, 0, 0, 0, -1, 0.1), 4.2)


if __name__ == "__main__":
    if sys.argv[1:] == ["--report"]:
        print(json.dumps(audit(), indent=2))
    else:
        unittest.main()
