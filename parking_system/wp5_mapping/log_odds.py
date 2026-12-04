"""Log-odds occupancy grid mapping with known poses (lecture S5).

Each cell holds l = log(p / (1 - p)). A scan adds l_occ to the cell a beam ends in
and l_free to the cells it passes through, clamped to [l_min, l_max]. Cells never
crossed by a beam stay unknown. Per-cell hit and miss counts are kept as evidence.
"""
import json
import math
from pathlib import Path

import numpy as np

from ..common.geometry import compose, to_local
from ..common.obstacle_map import ObstacleMap

CONFIG = Path(__file__).resolve().parents[2]/"config/mapping.json"


class LogOddsMapper:
    def __init__(self, cfg=None):
        cfg = cfg or json.loads(CONFIG.read_text())
        self.cfg = cfg
        self.resolution = cfg["resolution_m"]
        self.origin = tuple(cfg["origin"])
        self.width = int(round(cfg["size_m"][0]/self.resolution))
        self.height = int(round(cfg["size_m"][1]/self.resolution))
        self.mount = tuple(cfg["lidar_mount"])
        self.log_odds = np.full((self.height, self.width), cfg["l_prior"], dtype=float)
        self.hits = np.zeros((self.height, self.width), dtype=np.int32)
        self.misses = np.zeros((self.height, self.width), dtype=np.int32)

    @property
    def observed(self):
        return (self.hits + self.misses) > 0

    def cells(self, points):
        """Flat cell index of each point, or -1 if outside the grid."""
        local = to_local(self.origin, points)
        i = np.floor(local[:, 0]/self.resolution).astype(int)
        j = np.floor(local[:, 1]/self.resolution).astype(int)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        return np.where(inside, j*self.width + i, -1)

    def integrate(self, robot_pose, ranges, angle_min, angle_increment, range_min, range_max):
        """Add one scan taken at robot_pose (rear axle, map frame)."""
        sx, sy, syaw = compose(robot_pose, self.mount)
        r = np.asarray(ranges, dtype=float)
        angles = syaw + angle_min + np.arange(len(r))*angle_increment
        valid = np.isfinite(r) & (r >= range_min) & (r < range_max)
        no_return = np.isposinf(r) | (r >= range_max)
        free_len = np.where(valid, r, 0.0)
        free_len[no_return] = min(self.cfg["no_return_free_m"], range_max)

        # Sample every beam from the sensor out to its free length.
        step = self.cfg["sample_step_cells"]*self.resolution
        n = np.ceil(free_len/step).astype(int)
        beam = np.repeat(np.arange(len(r)), n)
        s = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n))*step
        free_pts = np.column_stack((sx + s*np.cos(angles[beam]), sy + s*np.sin(angles[beam])))
        end_pts = np.column_stack((sx + r[valid]*np.cos(angles[valid]),
                                   sy + r[valid]*np.sin(angles[valid])))

        # Each cell is updated at most once per scan; an endpoint beats a pass-through.
        hit = np.unique(self.cells(end_pts))
        hit = hit[hit >= 0]
        miss = np.unique(self.cells(free_pts))
        miss = np.setdiff1d(miss[miss >= 0], hit)

        l0, lo, hi = self.cfg["l_prior"], self.cfg["l_min"], self.cfg["l_max"]
        L = self.log_odds.reshape(-1)
        L[hit] = np.clip(L[hit] + self.cfg["l_occ"] - l0, lo, hi)
        L[miss] = np.clip(L[miss] + self.cfg["l_free"] - l0, lo, hi)
        self.hits.reshape(-1)[hit] += 1
        self.misses.reshape(-1)[miss] += 1

    def probability(self):
        return 1.0 - 1.0/(1.0 + np.exp(self.log_odds))

    def occupancy(self):
        """Jen's ObstacleMap values: -1 unknown, otherwise 0..100."""
        data = np.rint(100*self.probability()).astype(np.int16)
        data[~self.observed] = -1
        return data

    def to_obstacle_map(self):
        return ObstacleMap(self.occupancy(), self.width, self.height, self.resolution, self.origin)


def updates_to_reach(value, per_update, cfg):
    """Number of identical updates from the prior until the 0..100 value reaches Jen's threshold."""
    target = math.log(value/(100 - value))
    l, n = cfg["l_prior"], 0
    while (l < target if per_update > 0 else l > target) and n < 1000:
        l = min(max(l + per_update - cfg["l_prior"], cfg["l_min"]), cfg["l_max"])
        n += 1
    return n if (l >= target if per_update > 0 else l <= target) else None
