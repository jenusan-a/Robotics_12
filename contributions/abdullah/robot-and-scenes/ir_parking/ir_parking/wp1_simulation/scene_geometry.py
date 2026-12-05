# Reused from our earlier group repo Rohan-Harvey/IR_Group12, parking_lot_sim/scripts/scene_geometry.py
# (LIMO_Autonomous_Parking_v0.7.4.zip, uploaded by Yu Chang, commit b94985b). See docs/REUSE.md.
# Copyright (c) 2026 parking_lot_sim contributors. MIT License, full text in LICENSE.parking_lot_sim.MIT.
# Changes: none to the functions; comments added.
"""Shared two-dimensional footprint geometry; standard library only.

WP1 uses these to check that generated scenes have no overlapping obstacles.
"""

import math


def rectangle(center, length, width, yaw):
    """Corners of a length x width rectangle centred at ``center`` and rotated by ``yaw``."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(center[0] + c * x - s * y, center[1] + s * x + c * y)
            for x, y in [(-length / 2, -width / 2), (length / 2, -width / 2),
                         (length / 2, width / 2), (-length / 2, width / 2)]]


def overlaps(first, second):
    """Separating-axis test; touching oriented rectangles count as overlapping."""
    for polygon in (first, second):
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (b[1] - a[1], a[0] - b[0])
            p = [axis[0] * x + axis[1] * y for x, y in first]
            q = [axis[0] * x + axis[1] * y for x, y in second]
            if max(p) < min(q) or max(q) < min(p):
                return False
    return True
