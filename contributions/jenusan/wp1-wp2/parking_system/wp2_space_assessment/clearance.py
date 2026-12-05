import math

import numpy as np

from ..common.geometry import to_world


def clearances(grid, goal, vehicle, cfg, step=0.1):
    """Predicted room around the parked robot, measured on the map.

    Works in the goal frame: rear axle at the goal, x pointing out of the bay
    (the robot is parked facing the aisle), y to the robot's left.  Rays start
    on the robot's centreline (sides) or rear axle (rear) so an obstacle that
    intrudes into the body gives 0.0 instead of being skipped.  A side with no
    occupied cell within ``clearance_range_m`` of the body returns None.
    Accuracy is limited by the map resolution (0.05 m).
    """
    reach = cfg["clearance_range_m"]
    xs = np.append(np.arange(-vehicle.rear, vehicle.front, step), vehicle.front)
    ys = np.append(np.arange(-vehicle.half_width, vehicle.half_width, step), vehicle.half_width)

    def nearest(local_starts, local_direction, body_extent):
        starts = to_world(goal, local_starts)
        hits = [grid.ray(s, goal[2] + local_direction, body_extent + reach) for s in starts]
        hits = [h for h in hits if h is not None]
        return None if not hits else round(max(0.0, min(hits) - body_extent), 3)

    on_axis = np.zeros_like(xs)
    left = nearest(np.column_stack((xs, on_axis)), math.pi/2, vehicle.half_width)
    right = nearest(np.column_stack((xs, on_axis)), -math.pi/2, vehicle.half_width)
    rear = nearest(np.column_stack((np.zeros_like(ys), ys)), math.pi, vehicle.rear)
    sides = [c for c in (left, right) if c is not None]
    return {"left_clearance_m": left, "right_clearance_m": right, "rear_clearance_m": rear,
            "min_side_clearance_m": min(sides) if sides else None}
