#!/usr/bin/env python3
"""Sweep the S3 opening width through the offline parking checks (no ROS or Gazebo).

Finds where each check starts to accept the fixed S3 goal:

* final_only: the parked footprint plus clearance is free of occupied cells, and
* full_path: final_only plus a wp3_manoeuvre.reverse_entries path. Its first
  accepted width is the full check's entry-search limit, a property of that
  search and not a feasibility boundary.

The grid is noise-free: collision geometry and surveyed car envelopes are
rasterised at cell centres and every cell counts as observed. The neighbours
are placed as in wp1_simulation.boundary_cases. Cell boundaries fall at
multiples of 0.12 m, so --shifts moves the bay, its cars and the goal
together by sub-cell amounts to show how the thresholds depend on alignment.
"""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system import PROJECT_ROOT  # noqa: E402
from parking_system.common.geometry import Point  # noqa: E402
from parking_system.common.vehicle import Footprint  # noqa: E402
from parking_system.wp1_simulation import boundary_cases as boundary  # noqa: E402
from parking_system.wp3_manoeuvre.reverse_parking import reverse_entries  # noqa: E402
from parking_system.wp5_mapping.occupancy import OccupancySnapshot  # noqa: E402


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    a: float
    b: float
    yaw: float = 0.0


def pose_of(element):
    return tuple(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))


def compose(parent, local):
    x, y, z, _, _, yaw = parent
    u, v, w, r, p, h = local
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*u-s*v, y+s*u+c*v, z+w, r, p, yaw+h


def world_boxes(world, cars):
    """Planar boxes of every static model; surveyed envelopes stand in for cars."""
    boxes = []
    for model in world.findall("model"):
        name = model.attrib["name"]
        if model.findtext("static") != "true" or name == "ground_and_asphalt":
            continue
        if name in cars:
            x, y, _, _, _, yaw = pose_of(model)
            length, width, _ = cars[name]["envelope_m"]
            boxes.append(Box(x, y, length/2, width/2, yaw))
            continue
        for link in model.findall("link"):
            frame = compose(pose_of(model), pose_of(link))
            for collision in link.findall("collision"):
                x, y, _, roll, pitch, yaw = compose(frame, pose_of(collision))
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
                boxes.append(Box(x, y, length/2, width/2, yaw))
    return boxes


def rasterise(boxes, resolution):
    """Snapshot with every cell whose centre lies in a box occupied, all others observed free."""
    cells = []
    for box in boxes:
        c, s = math.cos(box.yaw), math.sin(box.yaw)
        reach_x, reach_y = abs(c)*box.a+abs(s)*box.b, abs(s)*box.a+abs(c)*box.b
        low = np.floor(np.array([box.x-reach_x, box.y-reach_y])/resolution).astype(int)
        high = np.floor(np.array([box.x+reach_x, box.y+reach_y])/resolution).astype(int)
        xx, yy = np.meshgrid(np.arange(low[0], high[0]+1), np.arange(low[1], high[1]+1))
        dx, dy = (xx+0.5)*resolution-box.x, (yy+0.5)*resolution-box.y
        inside = (np.abs(c*dx+s*dy) <= box.a+1e-9) & (np.abs(-s*dx+c*dy) <= box.b+1e-9)
        cells.append(np.column_stack((xx[inside], yy[inside])))
    cells = np.concatenate(cells)
    padding = math.ceil(5/resolution)
    origin = cells.min(axis=0)-padding
    shape = tuple((cells.max(axis=0)-origin+padding+1)[::-1])
    odds = np.full(shape, -16, dtype=np.int8)
    x, y = (cells-origin).T
    odds[y, x] = 16
    return OccupancySnapshot(resolution, tuple(int(v) for v in origin), odds, np.ones(shape, dtype=bool))


def frange(start, stop, step):
    count = int(round((stop-start)/step))
    return [round(start+i*step, 6) for i in range(count+1)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--start", type=float, default=2.00)
    parser.add_argument("--stop", type=float, default=3.60)
    parser.add_argument("--step", type=float, default=0.02)
    parser.add_argument("--shifts", type=int, default=12, help="Sub-cell bay positions (0.01 m apart); 1 = as built")
    args = parser.parse_args()
    root = PROJECT_ROOT
    robot = json.loads((root/"config/limo.json").read_text())
    settings = json.loads((root/"config/parking.json").read_text())
    truth = json.loads((root/"config/scene_ground_truth.json").read_text())
    cars = {bay["car"]["model_name"]: bay["car"] for bay in truth["bays"] if bay.get("car")}
    s3 = (root/boundary.world_name("S3")).read_text()
    goal = next(case for case in truth["scenarios"] if case["id"] == "S3")["goal_pose_m_deg"]
    footprint = Footprint.from_robot(robot)
    offset = (footprint.front+footprint.back)/2  # body centre to rear axle
    margin, radius = settings["parking_clearance_m"], settings["planning_radius_m"]
    resolution = settings["grid_resolution_m"]

    def decide(width, shift):
        x = goal[0]+shift
        text = s3
        for direction, name in zip((-1, 1), boundary.NEIGHBOURS):
            current = boundary.model_pose(text, name)
            text = boundary.replace_model_pose(
                text, name, [x+direction*(width/2+boundary.half_extent_x(cars[name])), *current[1:]])
        grid = rasterise(world_boxes(ET.fromstring(text.encode()).find("world"), cars), resolution)
        yaw = math.radians(goal[2])
        pose = Point(x-offset*math.cos(yaw), goal[1]-offset*math.sin(yaw), yaw, 0)
        occupied, observed = grid.area(pose, footprint.bounds(margin, parked=True))
        final = not occupied and observed >= 0.94
        entries = sum(1 for _ in reverse_entries(grid, pose, footprint, radius, margin)) if final else 0
        return final, entries

    widths = frange(args.start, args.stop, args.step)
    print(f"margin {margin} m, turn radius {radius} m, cell {resolution} m, bay x {goal[0]}")
    summary = []
    for index in range(args.shifts):
        shift = round(0.01*index, 2)
        rows = [(width, *decide(width, shift)) for width in widths]
        if index == 0:
            print("| Width (m) | final_only | full_path | Reverse entries found |")
            print("|---:|:---:|:---:|---:|")
            for width, final, entries in rows:
                print(f"| {width:.2f} | {'ACCEPT' if final else 'reject'} | "
                      f"{'ACCEPT' if entries else 'reject'} | {entries} |")
        full = [bool(entries) for _, _, entries in rows]
        final = [final for _, final, _ in rows]
        summary.append((shift, min((w for w, f in zip(widths, final) if f), default=None),
                        min((w for w, f in zip(widths, full) if f), default=None),
                        final == sorted(final), full == sorted(full)))
    print("\n| Bay shift (m) | final_only accepts from (m) | full_path accepts from (m) | Monotonic (final, full) |")
    print("|---:|---:|---:|:---:|")
    for shift, final_from, full_from, final_mono, full_mono in summary:
        print(f"| {shift:.2f} | {final_from} | {full_from} | {final_mono}, {full_mono} |")


if __name__ == "__main__":
    main()
