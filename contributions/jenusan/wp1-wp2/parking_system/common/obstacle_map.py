import math

import numpy as np

from .geometry import to_world

OCCUPIED, FREE = 65, 25


class ObstacleMap:
    def __init__(self, data, width, height, resolution, origin, low=None):
        self.data = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)
        self.low = low

    def classify(self, points, ground_free=False):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        d = points - self.origin[:2]
        i = np.floor((c*d[:, 0] + s*d[:, 1])/self.resolution).astype(int)
        j = np.floor((-s*d[:, 0] + c*d[:, 1])/self.resolution).astype(int)
        inside = (i >= 0) & (i < self.data.shape[1]) & (j >= 0) & (j < self.data.shape[0])
        value = np.full(len(points), -1, dtype=np.int16)
        value[inside] = self.data[j[inside], i[inside]]
        occupied = value >= OCCUPIED
        free = (value >= 0) & (value <= FREE)
        if self.low is not None:
            low = self.low.lookup(points)
            occupied |= low > self.low.L_OCCUPIED
            if ground_free:
                free &= low < 0
        return occupied, free & ~occupied

    def rectangle(self, frame, x0, x1, y0, y1, step=0.05):
        xs = np.arange(x0, x1 + 1e-9, step)
        ys = np.arange(y0, y1 + 1e-9, step)
        grid = np.stack(np.meshgrid(xs, ys), axis=-1).reshape(-1, 2)
        return to_world(frame, grid)

    def summary(self, points):
        occupied, free = self.classify(points)
        return int(occupied.sum()), float(free.mean()) if len(points) else 0.0

    def ray(self, start, direction, length, step=0.05):
        s = np.arange(0.0, length, step)
        points = np.asarray(start)[None, :2] + s[:, None]*np.array([math.cos(direction),
                                                                    math.sin(direction)])
        occupied, _ = self.classify(points)
        hits = np.flatnonzero(occupied)
        return float(s[hits[0]]) if len(hits) else None
