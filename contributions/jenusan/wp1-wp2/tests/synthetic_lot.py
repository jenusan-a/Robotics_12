import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def boxes(include_cases=True):
    truth = json.loads((ROOT/"config/scene_ground_truth.json").read_text())
    design = json.loads((ROOT/"config/lot_design.json").read_text())
    out = []
    for bay in truth["bays"]:
        x, y, _ = bay["car"]["position_m"]
        length, width, _ = bay["car"]["envelope_m"]
        out.append((x, y, bay["car"]["yaw_rad"], length, width, False))
    x0, y0, x1, y1 = design["outer_bounds_xyxy_m"]
    t = design["wall_thickness_m"]
    entry = design["aisle_rear_y_m"][0]
    half = design["entrance_width_m"]/2
    out += [((x0 + x1)/2, y1, 0, x1 - x0, t, False), ((x0 + x1)/2, y0, 0, x1 - x0, t, False),
            (x1, 0, 0, t, y1 - y0, False),
            (x0, (entry + half + y1)/2, 0, t, y1 - entry - half, False),
            (x0, (entry - half + y0)/2, 0, t, entry - half - y0, False)]
    if include_cases:
        out += [(*o["centre_m"], o["yaw_rad"], *o["size_m"][:2], True) for o in truth["obstacles"]]
    return out


def lot_map(resolution=0.05):
    x0, y0, x1, y1 = -36.0, -16.0, 28.0, 16.0
    w, h = int((x1 - x0)/resolution), int((y1 - y0)/resolution)
    data = np.zeros((h, w), dtype=np.int16)
    ys, xs = np.mgrid[0:h, 0:w]
    px, py = x0 + (xs + 0.5)*resolution, y0 + (ys + 0.5)*resolution
    design = json.loads((ROOT/"config/lot_design.json").read_text())
    bx0, by0, bx1, by1 = design["outer_bounds_xyxy_m"]
    entry = design["aisle_rear_y_m"][0]
    corridor = (px < bx0) & (np.abs(py - entry) < design["entrance_width_m"]/2)
    data[~(((px > bx0) & (px < bx1) & (py > by0) & (py < by1)) | corridor)] = -1
    for cx, cy, yaw, length, width, _ in boxes():
        c, s = math.cos(yaw), math.sin(yaw)
        lx = c*(px - cx) + s*(py - cy)
        ly = -s*(px - cx) + c*(py - cy)
        inside = (np.abs(lx) <= length/2) & (np.abs(ly) <= width/2)
        edge = inside & ((np.abs(lx) > length/2 - 1.5*resolution) | (np.abs(ly) > width/2 - 1.5*resolution))
        data[inside] = -1
        data[edge] = 100
    corridor_walls = corridor & (np.abs(np.abs(py - entry) - design["entrance_width_m"]/2) < 0.1)
    data[corridor_walls] = 100
    return data, w, h, resolution, (x0, y0, 0.0)
