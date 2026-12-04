"""Candidate parking spaces inferred from the sensor map: aisle direction, bounded openings, bays."""

import math

import numpy as np

from ..common.geometry import Point, distance, wrap
from .assessment import BAY_FRONT_SETBACK_M, slot_score


def observed_row_bays(grid, pose, footprint, heading):
    """Infer bay mouths from two aligned, depth-supported flanks of a parking row."""
    step = 2*grid.resolution
    along = np.arange(-9.6, 9.7, step)
    depth = np.arange(0.0, 12.1, step)
    c, s = math.cos(heading), math.sin(heading)
    bays = []
    for side in (-1, 1):
        x = np.floor((pose.x+c*along[None, :]-side*s*depth[:, None])/grid.resolution).astype(int)-grid.origin[0]
        y = np.floor((pose.y+s*along[None, :]+side*c*depth[:, None])/grid.resolution).astype(int)-grid.origin[1]
        inside = (x >= 0) & (x < grid.width) & (y >= 0) & (y < grid.height)
        occupied = np.zeros(inside.shape, dtype=bool)
        occupied[inside] = grid.occupied[y[inside], x[inside]]
        # Sample adjacent cells too: a thin measured side can fall between columns.
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            valid = inside & (x+dx >= 0) & (x+dx < grid.width) & (y+dy >= 0) & (y+dy < grid.height)
            occupied[valid] |= grid.occupied[y[valid]+dy, x[valid]+dx]
        yaw = wrap(heading-side*math.pi/2)
        for mouth in range(math.ceil(1.6/step), math.floor(8.0/step)+1, 2):
            flanks = occupied[mouth:mouth+math.ceil(3.1/step)]
            columns = np.flatnonzero(flanks.sum(axis=0) >= math.ceil(1.85/step))
            for left, right in zip(columns, columns[1:]):
                width = (right-left)*step
                if not 2*footprint.half_width+0.22 <= width <= 4*footprint.parked_half_width+3.0:
                    continue
                ends = [np.flatnonzero(occupied[:, k]) for k in (left, right)]
                fronts = [end[0] for end in ends]
                if (any(not mouth-5 <= i <= mouth+3 for i in fronts)
                        or abs(fronts[0]-fronts[1])*step > 0.60):
                    continue
                offset = (along[left]+along[right])/2
                insertion = step*max(fronts)+footprint.front+BAY_FRONT_SETBACK_M
                point = Point(pose.x+c*offset-side*s*insertion,
                              pose.y+s*offset+side*c*insertion, yaw, 0)
                if all(distance(point, other) > 1.0 for other in bays):
                    bays.append(point)
    return bays

def observed_openings(grid, pose, heading):
    """Find sensor-supported opening mouths before applying any parking limits."""
    across = np.arange(-6.0, 6.01, grid.resolution)
    step = 2*grid.resolution
    depths = np.arange(1.8, 10.0, step)
    c, s = math.cos(heading), math.sin(heading)
    for side in (-1, 1):
        x = np.floor((pose.x+c*across-side*s*depths[:, None])/grid.resolution).astype(int)-grid.origin[0]
        y = np.floor((pose.y+s*across+side*c*depths[:, None])/grid.resolution).astype(int)-grid.origin[1]
        valid = (0 <= x) & (x < grid.width) & (0 <= y) & (y < grid.height)
        occupied, free = np.zeros_like(valid), np.zeros_like(valid)
        occupied[valid] = grid.occupied[y[valid], x[valid]]
        free[valid] = grid.free[y[valid], x[valid]]
        bands = occupied.copy()
        bands[1:] |= occupied[:-1]
        bands[:-1] |= occupied[1:]
        profiles = []
        for row, seen_free in zip(bands, free):
            hits = np.flatnonzero(row)
            profiles.append([(across[left], across[right]) for left, right in zip(hits, hits[1:])
                             if 1.20 <= across[right]-across[left] <= 7.0
                             and seen_free[left+1:right].mean() >= 0.65])
        found = []
        for i, sections in enumerate(profiles[:-3]):
            if depths[i] > 7.5:
                break
            for left, right in sections:
                centre = (left+right)/2
                if abs(centre) > 3.6 or any(abs(centre-other) < 1.25 for other in found):
                    continue
                widths = [right-left]
                for profile in profiles[i+1:i+4]:
                    matches = [(a, b) for a, b in profile if a < centre < b and abs((a+b)/2-centre) <= 1.0]
                    if matches:
                        a, b = min(matches, key=lambda ab: abs(sum(ab)/2-centre))
                        widths.append(b-a)
                if len(widths) < 3:
                    continue
                found.append(centre)
                mouth = Point(pose.x+c*centre-side*s*depths[i], pose.y+s*centre+side*c*depths[i],
                              wrap(heading-side*math.pi/2), 0)
                yield mouth, float(np.median(widths))

def candidate_poses(grid, pose, footprint, excluded, margin=0.10, aisle_yaw=None, *, survey_trace=()):
    """Find perpendicular openings bounded by sensed occupancy on both sides."""
    aisle_yaw = pose.yaw if aisle_yaw is None else aisle_yaw
    c, s = math.cos(aisle_yaw), math.sin(aisle_yaw)
    scored = []
    for sign in (-1, 1):
        heading = wrap(aisle_yaw-sign*math.pi/2)
        for along in np.arange(-8.0, 7.1, 0.24):
            for depth in np.arange(2.8, 7.1, 0.40):
                x = pose.x+c*along-sign*s*depth
                y = pose.y+s*along+sign*c*depth
                point = Point(x, y, heading, 0)
                if any(distance(point, other) < 0.70 for other in excluded):
                    continue
                score = slot_score(grid, point, footprint, margin, survey_trace)
                if score is not None:
                    scored.append((score-0.011*abs(along)+0.008*depth, point))
    scored.sort(key=lambda item: item[0], reverse=True)
    selected = []
    for _, point in scored:
        if all(distance(point, other) > 0.55 for other in selected):
            selected.append(point)
    return selected

def row_axis_vote(rays):
    """A fourth angular harmonic combines orthogonal straight surfaces."""
    if len(rays) < 7:
        return 0j
    vote = 0j
    for i in range(0, len(rays)-6, 6):
        group = rays[i:i+7]
        if not all(point[2] for point in group):
            continue
        a, b = group[0], group[-1]
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if not 0.30 <= length <= 2.4:
            continue
        if max(abs(dx*(p[1]-a[1])-dy*(p[0]-a[0])) for p in group[1:-1]) > 0.08*length:
            continue
        if max(math.hypot(x[0]-y[0], x[1]-y[1]) for x, y in zip(group, group[1:])) > 0.55:
            continue
        angle = 4*math.atan2(dy, dx)
        vote += length*complex(math.cos(angle), math.sin(angle))
    return vote

def aligned_aisle(yaw, vote):
    if abs(vote) < 1.0:
        return yaw
    axis = math.atan2(vote.imag, vote.real)/4
    return wrap(axis+round((yaw-axis)/(math.pi/2))*math.pi/2)
