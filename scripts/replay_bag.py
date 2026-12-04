#!/usr/bin/env python3
"""Rebuild maps from a recorded bag, run Jen's detector on them, and measure gaps and pose error.

Run (ROS sourced): python3 scripts/replay_bag.py s2 [--drift]   (reads results/bags/s2)
--drift adds seeded odometry drift, then corrects it with scan matching against the map being built.
python3 scripts/replay_bag.py s1 s2 --sweep  prints one table: SEEDS seeds at each drift strength, with and
without scan matching.
Maps use scans and TF only. The evaluation pose and ground truth are used afterwards, for comparison only.
"""
from bisect import bisect_right
import json
import math
from pathlib import Path
import sys

import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"scripts"), str(ROOT/"tests")]
from parking_system.common.geometry import Vehicle, compose, inverse, to_local, wrap
from parking_system.wp1_simulation.ros_io import pose_tuple, stamp_seconds
from parking_system.wp2_space_assessment.bay import Decision
from parking_system.wp5_mapping.log_odds import CONFIG, LogOddsMapper
from detect_on_map import DETECT_AT, decide, load_case, picture
from mapping_node import SCANS, pose_at, scan_args

LAYERS = json.loads(CONFIG.read_text())["layers"]
DRIFT_SEED = 0
SEEDS, STRENGTHS = range(5), (0.5, 1.0, 2.0)
SCALE_ERROR = 0.01                  # 1 % distance error, e.g. a wrong wheel radius
YAW_DRIFT = math.radians(0.3)       # heading bias per metre driven, e.g. uneven tyres
YAW_NOISE = math.radians(0.05)      # random heading error per odometry message


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    msgs = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msgs.append((topic, deserialize_message(data, kinds[topic])))
    return msgs


def tf_buffer(msgs):
    buffer = Buffer(cache_time=Duration(seconds=3600))
    for topic, m in msgs:
        if topic == "/tf":
            for t in m.transforms:
                buffer.set_transform(t, "bag")
        elif topic == "/tf_static":
            for t in m.transforms:
                buffer.set_transform_static(t, "bag")
    return buffer


def drift(track, seed=DRIFT_SEED, strength=1.0):
    """Seeded drifting copy of the odometry track, from the same increments with scale and heading errors
    times strength. Returns pose(t, true_pose): the drifted estimate of a pose taken at time t."""
    rng = np.random.default_rng(seed)
    times, true = [t for t, _ in track], [p for _, p in track]
    out = [true[0]]
    for a, b in zip(true, true[1:]):
        dx, dy, dth = compose(inverse(a), b)
        scale = 1 + strength*SCALE_ERROR
        out.append(compose(out[-1], (dx*scale, dy*scale, dth + strength*(YAW_DRIFT*math.hypot(dx, dy)
                                                                         + rng.normal(0.0, YAW_NOISE)))))
    offset = [compose(d, inverse(p)) for d, p in zip(out, true)]
    return lambda t, pose: compose(offset[max(bisect_right(times, t) - 1, 0)], pose)


def rebuild(msgs, buffer, layers, frame="odom", drifted=None, match=False):
    """Map from all scans. With match, each main-lidar scan corrects the pose by scan matching; the running
    correction plays the role of SLAM's map -> odom. Returns the grid and estimate(stamp) for pose error."""
    mapper = LogOddsMapper(dict(json.loads(CONFIG.read_text()), layers=layers))
    fixes = [(-math.inf, (0.0, 0.0, 0.0))]

    def estimate(stamp):
        pose = pose_at(buffer, stamp, frame)
        if pose is None:
            return None
        t = stamp_seconds(stamp)
        pose = drifted(t, pose) if drifted else pose
        return compose(fixes[bisect_right([f[0] for f in fixes], t) - 1][1], pose)

    for topic, m in msgs:
        if topic not in SCANS or m.header.frame_id not in mapper.layer:
            continue
        pose = estimate(m.header.stamp)
        if pose is None:
            continue
        if match and m.header.frame_id == "lidar_link":
            raw = compose(inverse(fixes[-1][1]), pose)
            pose = mapper.match(pose, *scan_args(m))
            fixes.append((stamp_seconds(m.header.stamp), compose(pose, inverse(raw))))
        mapper.integrate(pose, *scan_args(m))
    return mapper.to_obstacle_map(), estimate


def pose_error(msgs, estimate):
    """Mean and max position (m) and heading (deg) error against the evaluation pose at its own stamps,
    after aligning the estimate's frame to the world at the first matched stamp."""
    align, errors = None, []
    for topic, m in msgs:
        if topic != "/parking/evaluation_pose" or (est := estimate(m.header.stamp)) is None:
            continue
        truth = pose_tuple(m.pose.pose)
        align = align or compose(truth, inverse(est))
        p = compose(align, est)
        errors.append((math.dist(p[:2], truth[:2]), abs(math.degrees(wrap(p[2] - truth[2])))))
    e = np.array(errors)
    return e[:, 0].mean(), e[:, 0].max(), e[:, 1].mean(), e[:, 1].max()


def gap(grid, front, along, inward, depth=1.5, half=3.0):
    """Narrowest free width between occupied cells over a strip from the row front to the car centres.
    A single line misses car sides that only grazing beams reach; the strip uses the closest hit at any depth."""
    s, d = (a.reshape(-1, 1) for a in np.meshgrid(np.arange(-half, half + 1e-9, 0.05), np.arange(0.0, depth + 1e-9, 0.05)))
    occupied = grid.classify(np.asarray(front) + s*np.asarray(along) + d*np.asarray(inward))[0]
    s = s.ravel()
    left, right = s[(s < 0) & occupied], s[(s > 0) & occupied]
    return None if not len(left) or not len(right) else round(float(right.min() - left.max() - 0.05), 2)


def accepted(grid, estimate, c):
    """Jen's decision at the detection pose: (bay or None, whether it is accepted)."""
    _, b = decide(grid, estimate(c["at_detect"]), c["case_odom"], c["vehicle"])
    return b, b is not None and b.decision == Decision.ACCEPT


def sweep(c, msgs, buffer):
    """Rows of the drift table for one case: pose error mean +- spread over seeds, and wrong decisions."""
    rows = []
    for strength in STRENGTHS:
        for match in (False, True):
            errors, wrong = [], 0
            for seed in SEEDS:
                grid, estimate = rebuild(msgs, buffer, LAYERS, drifted=drift(c["track"], seed, strength), match=match)
                wrong += accepted(grid, estimate, c)[1] != (c["case"]["expected"] == "ACCEPT")
                errors.append(pose_error(msgs, estimate))
            m, sd = np.mean(errors, axis=0), np.std(errors, axis=0)
            rows.append(f"| {c['case']['id']} | {strength:g}x | {'on' if match else 'off'} | {m[0]:.3f} +- {sd[0]:.3f} | "
                        f"{m[1]:.3f} +- {sd[1]:.3f} | {m[2]:.2f} +- {sd[2]:.2f} | {wrong}/{len(SEEDS)} |")
    return rows


def setup(case_id, msgs, buffer):
    """Evaluation only: world <- odom from the first evaluation pose places the true gap in the odom frame."""
    odom = [m for topic, m in msgs if topic == "/odom"]
    track = [(stamp_seconds(m.header.stamp), pose_tuple(m.pose.pose)) for m in odom]
    world_from_odom = next((compose(pose_tuple(m.pose.pose), inverse(p)) for topic, m in msgs
                            if topic == "/parking/evaluation_pose" and (p := pose_at(buffer, m.header.stamp)) is not None), None)
    if world_from_odom is None:
        raise SystemExit("no evaluation pose in the bag matches odometry; cannot place the true gap")
    truth, case = load_case(case_id)
    to_odom = lambda p: to_local(world_from_odom, [p[:2]])[0]
    cx, cy = case["center_m"]
    front = cy + math.copysign(truth["bays"][0]["car"]["envelope_m"][0]/2, -cy)
    return {"case": case, "track": track, "vehicle": Vehicle.load(),
            "case_odom": dict(case, center_m=list(to_odom(case["center_m"]))),
            "front": to_odom((cx, front)), "inward": to_odom((cx, front - math.copysign(1.0, front - cy))) - to_odom((cx, front)),
            "along": (math.cos(track[0][1][2]), math.sin(track[0][1][2])),
            "at_detect": next(m.header.stamp for (_, p), m in zip(track, odom) if math.dist(p[:2], track[0][1][:2]) >= DETECT_AT)}


def main():
    cases = [a.lower() for a in sys.argv[1:] if not a.startswith("--")]
    table = ["| Case | Drift | Scan matching | Pos error mean (m) | Pos error max (m) | Yaw error mean (deg) | Wrong decisions |",
             "| --- | --- | --- | --- | --- | --- | --- |"]
    for case_id in cases:
        msgs = read(ROOT/"results/bags"/case_id)
        buffer = tf_buffer(msgs)
        c = setup(case_id, msgs, buffer)
        if "--sweep" in sys.argv:
            table += sweep(c, msgs, buffer)
            continue
        runs = [("Main lidar only, odometry", {"main": ["lidar_link"]}, {}),
                ("Main + low lidars, odometry", LAYERS, {})]
        if pose_at(buffer, c["at_detect"], "map") is not None:
            runs.append(("Main + low lidars, slam_toolbox", LAYERS, {"frame": "map"}))
        if "--drift" in sys.argv:
            drifted = drift(c["track"])
            runs += [("Main + low lidars, drifted odometry", LAYERS, {"drifted": drifted}),
                     ("Main + low lidars, drift + scan matching", LAYERS, {"drifted": drifted, "match": True})]
        print(f"=== {c['case']['id']}: {len(msgs)} messages, true gap {c['case']['opening_width_m']} m ===")
        maps, goals = {}, []
        for name, layers, options in runs:
            grid, estimate = rebuild(msgs, buffer, layers, **options)
            maps[name] = grid
            b, _ = accepted(grid, estimate, c)
            goals.append(b.goal if b else None)
            e = pose_error(msgs, estimate)
            print(f"  {name:42s} gap {gap(grid, c['front'], c['along'], c['inward'])} m; "
                  f"detect: {'not found' if b is None else f'{b.decision.value}, width {b.width:.2f} m'}; "
                  f"pose error mean/max: {e[0]:.3f}/{e[1]:.3f} m, {e[2]:.2f}/{e[3]:.2f} deg")
        out = ROOT/"results"/f"replay_{case_id}{'_drift' if '--drift' in sys.argv else ''}.png"
        picture(out, maps, [p for _, p in c["track"]], goals, c["case_odom"])
        print(f"Picture: {out.relative_to(ROOT)}")
    if "--sweep" in sys.argv:
        print(f"Drift sweep, {len(SEEDS)} seeds each, mean +- standard deviation over seeds; a wrong decision is "
              "accepting a REJECT case or not accepting an ACCEPT case (including not found).")
        print("\n".join(table))


if __name__ == "__main__":
    main()
