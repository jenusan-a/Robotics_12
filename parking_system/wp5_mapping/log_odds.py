"""Log-odds occupancy grid mapping with known poses (lecture S5), one layer per lidar height."""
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
        self.mounts = {frame: tuple(m) for frame, m in cfg["lidars"].items()}
        self.layer = {frame: k for k, frames in enumerate(cfg["layers"].values()) for frame in frames}
        shape = (len(cfg["layers"]), self.height, self.width)
        self.log_odds = np.full(shape, cfg["l_prior"], dtype=float)
        self.hits = np.zeros(shape, dtype=np.int32)
        self.misses = np.zeros(shape, dtype=np.int32)

    def cells(self, points):
        """Flat cell index of each point, -1 outside the grid."""
        local = to_local(self.origin, points)
        i = np.floor(local[:, 0]/self.resolution).astype(int)
        j = np.floor(local[:, 1]/self.resolution).astype(int)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        return np.where(inside, j*self.width + i, -1)

    def integrate(self, robot_pose, frame, ranges, angle_min, angle_increment, range_min, range_max):
        """Add one scan from the lidar `frame` (its frame_id), taken at robot_pose (rear axle)."""
        sx, sy, syaw = compose(robot_pose, self.mounts[frame])
        r = np.asarray(ranges, dtype=float)
        angles = syaw + angle_min + np.arange(len(r))*angle_increment
        valid = np.isfinite(r) & (r >= range_min) & (r < range_max)
        no_return = np.isposinf(r) | (r >= range_max)
        free_len = np.where(valid, r, 0.0)
        free_len[no_return] = min(self.cfg["no_return_free_m"], range_max)

        step = self.cfg["sample_step_cells"]*self.resolution
        n = np.ceil(free_len/step).astype(int)
        beam = np.repeat(np.arange(len(r)), n)
        s = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n))*step
        free_pts = np.column_stack((sx + s*np.cos(angles[beam]), sy + s*np.sin(angles[beam])))
        end_pts = np.column_stack((sx + r[valid]*np.cos(angles[valid]),
                                   sy + r[valid]*np.sin(angles[valid])))

        # One update per cell per scan; an endpoint beats a pass-through.
        hit = np.unique(self.cells(end_pts))
        hit = hit[hit >= 0]
        miss = np.unique(self.cells(free_pts))
        miss = np.setdiff1d(miss[miss >= 0], hit)

        l0, lo, hi = self.cfg["l_prior"], self.cfg["l_min"], self.cfg["l_max"]
        k = self.layer[frame]
        L = self.log_odds[k].reshape(-1)
        L[hit] = np.clip(L[hit] + self.cfg["l_occ"] - l0, lo, hi)
        L[miss] = np.clip(L[miss] + self.cfg["l_free"] - l0, lo, hi)
        self.hits[k].reshape(-1)[hit] += 1
        self.misses[k].reshape(-1)[miss] += 1

    def occupancy(self):
        """Jen's ObstacleMap values, -1 if no layer saw the cell.

        If any layer leans occupied (p >= 0.5) the most occupied layer wins, otherwise the most free one.
        """
        data = np.rint(100*(1 - 1/(1 + np.exp(self.log_odds)))).astype(np.int16)
        seen = self.hits + self.misses > 0
        most = np.where(seen, data, -1).max(axis=0)
        least = np.where(seen, data, 101).min(axis=0)
        return np.where(most >= 50, most, np.where(most < 0, -1, least)).astype(np.int16)

    def to_obstacle_map(self):
        return ObstacleMap(self.occupancy(), self.width, self.height, self.resolution, self.origin)


def updates_to_reach(value, per_update, cfg):
    """Identical updates from the prior until the 0..100 value reaches a threshold."""
    target = math.log(value/(100 - value))
    l, n = cfg["l_prior"], 0
    while (l < target if per_update > 0 else l > target) and n < 1000:
        l = min(max(l + per_update - cfg["l_prior"], cfg["l_min"]), cfg["l_max"])
        n += 1
    return n if (l >= target if per_update > 0 else l <= target) else None
