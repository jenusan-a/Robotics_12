#!/usr/bin/env python3
"""Rebuild the map from a recorded bag, run Jen's detector on it, and measure the test gap.

Run: python3 scripts/replay_bag.py s2   (reads results/bags/s2)
The map uses scans and TF only. The evaluation pose and ground truth are used afterwards,
only to place the true gap in the odom frame for comparison.
"""
import json
import math
from pathlib import Path
import sys

import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"scripts"), str(ROOT/"tests")]
from parking_system.common.geometry import Vehicle, compose, inverse, to_local
from parking_system.wp1_simulation.ros_io import pose_tuple, transform_pose
from parking_system.wp5_mapping.log_odds import CONFIG, LogOddsMapper
from detect_on_map import DETECT_AT, decide, load_case, picture
from mapping_node import BASE, FRAME, SCANS, integrate_scan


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


def rebuild(msgs, buffer, layers):
    mapper = LogOddsMapper(dict(json.loads(CONFIG.read_text()), layers=layers))
    used = sum(integrate_scan(mapper, buffer, m) for topic, m in msgs if topic in SCANS)
    return mapper.to_obstacle_map(), used


def gap(grid, centre, along, half=3.0):
    """Free width around centre along the aisle direction, between the first occupied cells each side."""
    s = np.arange(-half, half + 1e-9, 0.05)
    points = np.asarray(centre) + s[:, None]*np.asarray(along)
    occupied = grid.classify(points)[0]
    left, right = s[(s < 0) & occupied], s[(s > 0) & occupied]
    return None if not len(left) or not len(right) else round(float(right.min() - left.max() - 0.05), 2)


def main():
    case_id = sys.argv[1].lower()
    msgs = read(ROOT/"results/bags"/case_id)
    buffer = tf_buffer(msgs)
    track = [pose_tuple(m.pose.pose) for topic, m in msgs if topic == "/odom"]

    # Evaluation only: world <- odom from the first evaluation pose TF can match.
    world_from_odom = None
    for topic, m in msgs:
        if topic == "/parking/evaluation_pose" and buffer.can_transform(FRAME, BASE, Time.from_msg(m.header.stamp)):
            odom = transform_pose(buffer, FRAME, BASE, Time.from_msg(m.header.stamp))
            world_from_odom = compose(pose_tuple(m.pose.pose), inverse(odom))
            break
    if world_from_odom is None:
        raise SystemExit("no evaluation pose in the bag matches odometry; cannot place the true gap")
    truth, case = load_case(case_id)
    to_odom = lambda p: tuple(to_local(world_from_odom, [p[:2]])[0])
    case_odom = dict(case, center_m=list(to_odom(case["center_m"])))

    vehicle = Vehicle.load()
    start = track[0]
    pose = next(p for p in track if math.dist(p[:2], start[:2]) >= DETECT_AT)
    along = (math.cos(start[2]), math.sin(start[2]))
    cx, cy = case["center_m"]
    front = cy + math.copysign(truth["bays"][0]["car"]["envelope_m"][0]/2, -cy)
    print(f"=== {case['id']} bag: {len(msgs)} messages, {len(track)} odometry poses, true gap {case['opening_width_m']} m ===")
    maps, goals = {}, []
    for name, layers in (("Main lidar only", {"main": ["lidar_link"]}),
                         ("Main + low lidars", json.loads(CONFIG.read_text())["layers"])):
        grid, used = rebuild(msgs, buffer, layers)
        maps[f"Bag replay, {name.lower()}"] = grid
        mouth = gap(grid, to_odom((cx, front - math.copysign(0.3, front - cy))), along)
        middle = gap(grid, to_odom((cx, cy)), along)
        bays, b = decide(grid, pose, case_odom, vehicle)
        goals.append(b.goal if b else None)
        result = "not found" if b is None else f"{b.decision.value}, width {b.width:.2f} m"
        print(f"  {name:18s} {used} scans; gap 0.3 m inside the row {mouth} m, at car centres {middle} m; detect: {result}")
    out = ROOT/"results"/f"replay_{case_id}.png"
    picture(out, maps, track, goals, case_odom)
    print(f"Picture: {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
