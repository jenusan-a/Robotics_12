"""Simulated lidars on Jen's synthetic lot (whichever lot synthetic_lot.ROOT points at)."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

import synthetic_lot

REPO = Path(__file__).resolve().parents[1]
SENSORS = {"lidar_link": "lidar", "low_front_link": "low_front", "low_rear_link": "low_rear"}


def sensor(frame):
    world = ET.parse(REPO/"worlds/parking_lot.sdf").getroot()
    lidar = next(s for s in world.iter("sensor") if s.get("name") == SENSORS[frame])
    h, r = lidar.find("lidar/scan/horizontal"), lidar.find("lidar/range")
    samples = int(h.findtext("samples"))
    a0, a1 = float(h.findtext("min_angle")), float(h.findtext("max_angle"))
    return {"samples": samples, "angle_min": a0,
            "angle_increment": (a1 - a0)/(samples - 1),   # Gazebo spaces beams over samples - 1 gaps
            "range_min": float(r.findtext("min")), "range_max": float(r.findtext("max")),
            "noise_std": float(lidar.findtext("lidar/noise/stddev") or 0.0)}


def mount(frame):
    """Lidar frame in the rear_axle frame (x, y, yaw), and its height above the rear_axle frame."""
    joints = {j.get("name"): j.find("origin") for j in ET.parse(REPO/"urdf/parking_robot.urdf").getroot().iter("joint")}
    chain = [joints[n] for n in ("rear_axle_fixed", "base_fixed", f"{frame}_fixed")]
    xyz = [[float(v) for v in o.get("xyz").split()] for o in chain]
    yaw = float(chain[-1].get("rpy").split()[2])
    return (sum(p[0] for p in xyz), sum(p[1] for p in xyz), yaw), sum(p[2] for p in xyz)


def visible_boxes(lidar_height):
    """Cars and walls, plus case obstacles that reach the lidar plane."""
    truth = json.loads((synthetic_lot.ROOT/"config/scene_ground_truth.json").read_text())
    out = [b[:5] for b in synthetic_lot.boxes(include_cases=False)]
    out += [(*o["centre_m"], o["yaw_rad"], *o["size_m"][:2]) for o in truth["obstacles"]
            if o["size_m"][2] > lidar_height]
    return np.array(out, dtype=float)


def scan(sensor_pose, obstacles, s, rng=None):
    """Ranges to the nearest box face along each beam (slab method); inf if nothing in range."""
    a = sensor_pose[2] + s["angle_min"] + np.arange(s["samples"])*s["angle_increment"]
    dx, dy = np.cos(a), np.sin(a)
    best = np.full(len(a), np.inf)
    for cx, cy, yaw, length, width in obstacles:
        c, sn = math.cos(yaw), math.sin(yaw)
        ox, oy = c*(sensor_pose[0] - cx) + sn*(sensor_pose[1] - cy), -sn*(sensor_pose[0] - cx) + c*(sensor_pose[1] - cy)
        ux = np.where(np.abs(c*dx + sn*dy) < 1e-12, 1e-12, c*dx + sn*dy)
        uy = np.where(np.abs(-sn*dx + c*dy) < 1e-12, 1e-12, -sn*dx + c*dy)
        tx1, tx2 = (-length/2 - ox)/ux, (length/2 - ox)/ux
        ty1, ty2 = (-width/2 - oy)/uy, (width/2 - oy)/uy
        near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
        far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
        best = np.where((far >= near) & (near > 0) & (near < best), near, best)
    if rng is not None:
        best = best + rng.normal(0.0, s["noise_std"], len(best))
    best[best >= s["range_max"]] = np.inf
    best[best < s["range_min"]] = -np.inf          # REP 117: too close to measure
    return best
