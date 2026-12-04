"""Pure grid operations; navigation padding never changes measured cells."""

from array import array
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class PaddedGrid:
    width: int
    height: int
    border: int
    data: array


def validate_grid(width, height, resolution, data):
    if (width <= 0 or height <= 0 or len(data) != width*height
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError("Invalid occupancy-grid dimensions, resolution or data length")


def pad_grid(width, height, resolution, data, padding_m):
    """Add only unknown (-1) cells, retaining the original grid verbatim."""
    validate_grid(width, height, resolution, data)
    if not math.isfinite(padding_m) or padding_m < 0:
        raise ValueError("Map padding must be finite and nonnegative")
    border = math.ceil(padding_m/resolution)
    new_width, new_height = width+2*border, height+2*border
    result = array("b", [-1])*(new_width*new_height)
    source = array("b", data)
    for row in range(height):
        offset = (row+border)*new_width+border
        result[offset:offset+width] = source[row*width:(row+1)*width]
    return PaddedGrid(new_width, new_height, border, result)


def padded_origin(x, y, angle, border, resolution):
    distance = border*resolution
    c, s = math.cos(angle), math.sin(angle)
    return x-distance*c+distance*s, y-distance*s-distance*c


def preview_points(width, height, resolution, data, origin, max_points=60000):
    """Render occupied cell centres as little-endian XYZ points for RViz."""
    validate_grid(width, height, resolution, data)
    if max_points < 1:
        raise ValueError("Preview point limit must be positive")
    occupied = np.flatnonzero(np.asarray(data) >= 65)
    if len(occupied) > max_points:
        indices = np.linspace(0, len(occupied)-1, max_points, dtype=np.intp)
        occupied = occupied[indices]
    rows, columns = np.divmod(occupied, width)
    x, y = (columns+0.5)*resolution, (rows+0.5)*resolution
    c, s = math.cos(origin[2]), math.sin(origin[2])
    points = np.zeros((len(occupied), 3), dtype="<f4")
    points[:, 0] = origin[0]+c*x-s*y
    points[:, 1] = origin[1]+s*x+c*y
    return points.tobytes(), len(points)
