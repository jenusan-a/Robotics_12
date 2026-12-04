"""Simulated main lidar on Jen's synthetic lot (test and demo harness only).

Beam count, angle range, range limits and noise are read from the lidar in the generated
world; the mount comes from the URDF. Only objects taller than the lidar plane are seen.
"""
import json
import math
import xml.etree.ElementTree as ET

import numpy as np

from synthetic_lot import ROOT, boxes


def sensor():
    """The 'lidar' sensor settings from worlds/parking_lot.sdf."""
    world = ET.parse(ROOT/"worlds/parking_lot.sdf").getroot()
    lidar = next(s for s in world.iter("sensor") if s.get("name") == "lidar")
    h, r = lidar.find("lidar/scan/horizontal"), lidar.find("lidar/range")
    samples = int(h.findtext("samples"))
    a0, a1 = float(h.findtext("min_angle")), float(h.findtext("max_angle"))
    return {"samples": samples, "angle_min": a0,
            "angle_increment": (a1 - a0)/(samples - 1),   # Gazebo spaces beams over samples - 1 gaps
            "range_min": float(r.findtext("min")), "range_max": float(r.findtext("max")),
            "noise_std": float(lidar.findtext("lidar/noise/stddev"))}


def mount():
    """lidar_link relative to rear_axle from the URDF: (x, y, yaw) and height above the ground."""
    urdf = ET.parse(ROOT/"urdf/parking_robot.urdf").getroot()
    xyz = {j.get("name"): [float(v) for v in j.find("origin").get("xyz").split()]
           for j in urdf.iter("joint")}
    chain = [xyz["rear_axle_fixed"], xyz["base_fixed"], xyz["lidar_link_fixed"]]
    return (sum(p[0] for p in chain), sum(p[1] for p in chain), 0.0), sum(p[2] for p in chain)


def visible_boxes(lidar_height):
    """Cars and walls, plus case obstacles that reach the lidar plane."""
    truth = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
    out = [b[:5] for b in boxes(include_cases=False)]
    out += [(*o["centre_m"], o["yaw_rad"], *o["size_m"][:2]) for o in truth["obstacles"]
            if o["size_m"][2] > lidar_height]
    return np.array(out, dtype=float)


def scan(sensor_pose, obstacles, s, rng=None):
    """Ranges from the lidar at sensor_pose; inf where nothing is hit within range_max."""
    a = sensor_pose[2] + s["angle_min"] + np.arange(s["samples"])*s["angle_increment"]
    dx, dy = np.cos(a), np.sin(a)
    best = np.full(len(a), np.inf)
    for cx, cy, yaw, length, width in obstacles:
        c, sn = math.cos(yaw), math.sin(yaw)
        ox, oy = c*(sensor_pose[0] - cx) + sn*(sensor_pose[1] - cy), -sn*(sensor_pose[0] - cx) + c*(sensor_pose[1] - cy)
        ux, uy = c*dx + sn*dy, -sn*dx + c*dy
        ux = np.where(np.abs(ux) < 1e-12, 1e-12, ux)
        uy = np.where(np.abs(uy) < 1e-12, 1e-12, uy)
        tx1, tx2 = (-length/2 - ox)/ux, (length/2 - ox)/ux
        ty1, ty2 = (-width/2 - oy)/uy, (width/2 - oy)/uy
        near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
        far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
        hit = (far >= near) & (near > 0)
        best = np.where(hit & (near < best), near, best)
    if rng is not None:
        best = best + rng.normal(0.0, s["noise_std"], len(best))
    best[best >= s["range_max"]] = np.inf
    best[best < s["range_min"]] = -np.inf          # REP 117: too close to measure
    return best
