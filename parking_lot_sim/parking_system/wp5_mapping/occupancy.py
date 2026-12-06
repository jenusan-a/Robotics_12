"""Log-odds occupancy evidence built from the vehicle's own lidar scans."""

import math

import numpy as np


def grid_ray(x, y, end_x, end_y):
    """Integer Bresenham traversal, including its two endpoints."""
    dx, dy = abs(end_x-x), -abs(end_y-y)
    sx, sy = (1 if x < end_x else -1), (1 if y < end_y else -1)
    error = dx+dy
    while (x, y) != (end_x, end_y):
        yield x, y
        twice = 2*error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy
    yield end_x, end_y

class OccupancyEvidence:
    """Scaled log odds in odom. Keep raw local evidence independent of SLAM jumps."""

    def __init__(self, resolution, limit=16):
        self.resolution = resolution
        self.limit = limit
        self.cells = {}

    def cell(self, x, y):
        return math.floor(x/self.resolution), math.floor(y/self.resolution)

    def insert(self, origin, endpoints):
        start = self.cell(*origin)
        hits, misses = set(), set()
        for x, y, hit in endpoints:
            end = self.cell(x, y)
            misses.update(grid_ray(*start, *end))
            if hit:
                hits.add(end)
        for cell in misses-hits:
            self.cells[cell] = max(-self.limit, self.cells.get(cell, 0)-2)
        for cell in hits:
            self.cells[cell] = min(self.limit, self.cells.get(cell, 0)+5)

    def snapshot(self, low=(), *, ground_coverage=False):
        if not self.cells:
            return None
        x0 = min(x for x, _ in self.cells)
        y0 = min(y for _, y in self.cells)
        x1 = max(x for x, _ in self.cells)+1
        y1 = max(y for _, y in self.cells)+1
        odds = np.zeros((y1-y0, x1-x0), dtype=np.int8)
        seen = np.zeros_like(odds, dtype=bool)
        ground = np.zeros_like(seen) if ground_coverage else None
        for (x, y), count in self.cells.items():
            odds[y-y0, x-x0] = count
            seen[y-y0, x-x0] = True
        # Roof-scan obstacles only (vehicle height), before low-plane hits are merged.
        tall = odds >= 4 if ground_coverage else None
        # Low-plane hits are independent of rays that pass above a curb.
        for layer in low:
            for (x, y), count in layer.cells.items():
                if not (x0 <= x < x1 and y0 <= y < y1):
                    continue
                if ground_coverage and count <= -2:
                    ground[y-y0, x-x0] = True
                if count >= 5:
                    odds[y-y0, x-x0] = max(odds[y-y0, x-x0], count)
                    seen[y-y0, x-x0] = True
        return OccupancySnapshot(self.resolution, (x0, y0), odds, seen, ground, tall)

class OccupancySnapshot:
    def __init__(self, resolution, origin, odds, seen, ground=None, tall=None):
        self.resolution, self.origin = resolution, origin
        self.odds, self.seen = odds, seen
        self.ground = ground
        self.tall = tall
        self.occupied = odds >= 4
        self.free = odds <= -2
        self.height, self.width = odds.shape

    def at(self, point):
        x, y = self.index(point.x, point.y)
        if 0 <= x < self.width and 0 <= y < self.height:
            return int(self.odds[y, x])
        return 0

    def index(self, x, y):
        return math.floor(x/self.resolution)-self.origin[0], math.floor(y/self.resolution)-self.origin[1]

    def has_ground_observation(self, point):
        if self.ground is None:
            return True
        x, y = self.index(point.x, point.y)
        if not (0 <= x < self.width and 0 <= y < self.height):
            return False
        return self.ground[max(y-1, 0):y+2, max(x-1, 0):x+2].any()

    def window(self, pose, bounds):
        """Cells under an oriented rectangle: (mask, valid sub-mask, row slice, column slice)."""
        back, front, half_width = bounds
        # Expand by the cell's half diagonal so an intersecting occupied cell
        # cannot disappear between cell centres or when the rectangle rotates.
        cell_margin = self.resolution/math.sqrt(2)
        radius = math.hypot(max(abs(back), abs(front)), half_width)+cell_margin
        x0, y0 = self.index(pose.x-radius, pose.y-radius)
        x1, y1 = self.index(pose.x+radius, pose.y+radius)
        x = (np.arange(x0, x1+1)+self.origin[0]+0.5)*self.resolution-pose.x
        y = (np.arange(y0, y1+1)+self.origin[1]+0.5)*self.resolution-pose.y
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        longitude = c*x[None, :]+s*y[:, None]
        lateral = -s*x[None, :]+c*y[:, None]
        mask = ((back-cell_margin <= longitude) & (longitude <= front+cell_margin)
                & (np.abs(lateral) <= half_width+cell_margin))
        ix0, iy0 = max(x0, 0), max(y0, 0)
        ix1, iy1 = min(x1+1, self.width), min(y1+1, self.height)
        if ix1 <= ix0 or iy1 <= iy0:
            return mask, None, None, None
        return mask, mask[iy0-y0:iy1-y0, ix0-x0:ix1-x0], slice(iy0, iy1), slice(ix0, ix1)

    def area(self, pose, bounds):
        """Occupied cell intersection and observed-free ratio of an oriented rectangle."""
        mask, valid, rows, columns = self.window(pose, bounds)
        if valid is None:
            return False, 0.0
        occupied = np.any(valid & self.occupied[rows, columns])
        free = np.count_nonzero(valid & self.free[rows, columns])
        return bool(occupied), float(free/max(1, np.count_nonzero(mask)))

    def tall_occupied(self, pose, bounds):
        """Whether the roof scan saw an obstacle in the rectangle (any obstacle if no tall layer)."""
        if self.tall is None:
            return self.area(pose, bounds)[0]
        _, valid, rows, columns = self.window(pose, bounds)
        return valid is not None and bool(np.any(valid & self.tall[rows, columns]))

    def probabilities(self):
        data = (100/(1+np.exp(-self.odds.astype(float)/4))).round().astype(int)
        data[~self.seen] = -1
        return data.ravel().tolist()

def scan_rays(scan, pose, max_range, stride=1):
    """Yield odom endpoints. A no-return ray contributes free space only."""
    usable_range = min(scan.range_max, max_range)
    for i in range(0, len(scan.ranges), stride):
        value = scan.ranges[i]
        if not value >= scan.range_min or value == -math.inf:
            continue
        angle = pose.yaw+scan.angle_min+i*scan.angle_increment
        length = min(value, usable_range)
        yield (pose.x+math.cos(angle)*length, pose.y+math.sin(angle)*length,
               math.isfinite(value) and value < usable_range)
