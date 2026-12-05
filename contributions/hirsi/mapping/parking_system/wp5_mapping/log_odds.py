"""Log-odds occupancy grid mapping with known poses (lecture S5), one layer per lidar height."""
import json
import math
from pathlib import Path

import numpy as np

from ..common.geometry import compose, to_local, to_world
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
        self.reach = np.zeros(shape, dtype=bool)        # within range_max of that layer's lidar at some scan

    def cells(self, points):
        """Flat cell index of each point, -1 outside the grid."""
        local = to_local(self.origin, points)
        i = np.floor(local[:, 0]/self.resolution).astype(int)
        j = np.floor(local[:, 1]/self.resolution).astype(int)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        return np.where(inside, j*self.width + i, -1)

    def integrate(self, robot_pose, frame, ranges, angle_min, angle_increment, range_min, range_max):
        """Add one scan from the lidar `frame` (its frame_id), taken at robot_pose (rear axle)."""
        k = self.layer[frame]
        sx, sy, syaw = compose(robot_pose, self.mounts[frame])
        u, v = to_local(self.origin, [(sx, sy)])[0]/self.resolution
        rr = range_max/self.resolution
        i0, i1 = max(int(u - rr), 0), min(int(u + rr) + 1, self.width)
        j0, j1 = max(int(v - rr), 0), min(int(v + rr) + 1, self.height)
        di, dj = (np.arange(i0, i1) + 0.5 - u)**2, (np.arange(j0, j1) + 0.5 - v)**2
        self.reach[k, j0:j1, i0:i1] |= dj[:, None] + di[None, :] <= rr**2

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
        L = self.log_odds[k].reshape(-1)
        L[hit] = np.clip(L[hit] + self.cfg["l_occ"] - l0, lo, hi)
        L[miss] = np.clip(L[miss] + self.cfg["l_free"] - l0, lo, hi)
        self.hits[k].reshape(-1)[hit] += 1
        self.misses[k].reshape(-1)[miss] += 1

    def match(self, guess, frame, ranges, angle_min, angle_increment, range_min, range_max, step=0.05, turn=0.0087, n=3,
              sigma=0.15, sigma_turn=0.026):
        """Correlative scan matching (lecture S7): among poses within n steps of guess, the one whose scan
        endpoints land on the most occupied cells of the main layer, weighted by a Gaussian prior around the
        odometry guess (as slam_toolbox's distance and angle penalties) so a straight row of cars, which barely
        fixes the position along the aisle, cannot drag the pose along it. Keeps guess unless another pose scores higher."""
        r = np.asarray(ranges, dtype=float)
        a = angle_min + np.arange(len(r))*angle_increment
        ok = np.isfinite(r) & (r >= range_min) & (r < range_max)
        local = to_world(self.mounts[frame], np.column_stack((r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok]))))
        evidence = np.clip(self.log_odds[0], 0.0, None).reshape(-1)
        shifts = np.arange(-n, n + 1)*step
        dx, dy = (g.ravel() for g in np.meshgrid(shifts, shifts))

        def scores(yaw):
            pts = to_world((guess[0], guess[1], yaw), local)
            cells = self.cells((pts[None] + np.column_stack((dx, dy))[:, None]).reshape(-1, 2)).reshape(len(dx), -1)
            return np.where(cells >= 0, evidence[cells], 0.0).sum(axis=1)

        best, top = guess, scores(guess[2])[len(dx)//2]
        for turned in np.arange(-n, n + 1)*turn:
            yaw = guess[2] + turned
            score = scores(yaw)*np.exp(-0.5*((dx**2 + dy**2)/sigma**2 + (turned/sigma_turn)**2))
            if score.max() > top:
                top, k = score.max(), int(score.argmax())
                best = (guess[0] + dx[k], guess[1] + dy[k], yaw)
        return best

    def occupancy(self):
        """Jen's ObstacleMap values, -1 unknown.

        If any layer leans occupied (p >= 0.5) the most occupied layer wins. Otherwise the cell is unknown
        if a layer had it in reach but never saw it (unknown is not free), else the most free layer wins.
        """
        data = np.rint(100*(1 - 1/(1 + np.exp(self.log_odds)))).astype(np.int16)
        seen = self.hits + self.misses > 0
        most = np.where(seen, data, -1).max(axis=0)
        least = np.where(seen, data, 101).min(axis=0)
        unknown = (most < 0) | (self.reach & ~seen).any(axis=0)
        return np.where(most >= 50, most, np.where(unknown, -1, least)).astype(np.int16)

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
