from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


def wrap(angle):
    return (angle + math.pi) % (2*math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c*a[0] - s*a[1], s*a[0] - c*a[1], -a[2])


def to_local(frame, points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    c, s = math.cos(frame[2]), math.sin(frame[2])
    d = points - frame[:2]
    return np.column_stack((c*d[:, 0] + s*d[:, 1], -s*d[:, 0] + c*d[:, 1]))


def to_world(frame, points):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return np.column_stack((frame[0] + c*points[:, 0] - s*points[:, 1],
                            frame[1] + s*points[:, 0] + c*points[:, 1]))


@dataclass(frozen=True)
class Vehicle:
    rear: float
    front: float
    half_width: float
    wheelbase: float
    max_steer: float
    steered_half_width: float

    @classmethod
    def load(cls, path=None):
        """Body extent relative to the rear axle, from the robot description in config/limo.json.

        half_width is the body; steered_half_width also covers the front tyres at full steer.
        """
        robot = json.loads(Path(path or Path(__file__).resolve().parents[2]/"config/limo.json").read_text())
        length, width = robot["footprint_size_m"]
        centre, axle = robot["footprint_center_offset_m"][0], robot["rear_axle_offset_m"][0]
        return cls(rear=axle - (centre - length/2), front=centre + length/2 - axle, half_width=width/2,
                   wheelbase=robot["wheelbase_m"], max_steer=robot["steering_limit_rad"],
                   steered_half_width=robot["steered_envelope_width_m"]/2)

    @property
    def length(self):
        return self.rear + self.front

    @property
    def min_radius(self):
        return self.wheelbase/math.tan(self.max_steer)

    def contains(self, pose, points, margin=0.0):
        local = to_local(pose, points)
        return ((local[:, 0] >= -self.rear - margin) & (local[:, 0] <= self.front + margin)
                & (np.abs(local[:, 1]) <= self.half_width + margin))
