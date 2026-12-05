"""Decision methods scored by the offline harness (wp4_evaluation/offline_decisions.py).

Both methods take the same grid, proposed rear-axle pose, footprint and margin:

* final_only: the parked footprint is clear of occupied cells and at least 94 %
  observed free in the WP5 occupancy snapshot;
* full_path: final_only, and WP3's reverse_entries finds an entry whose swept path
  passes its own audit at the planning radius.

Add a callable to methods() to score another method on the same trials.
"""

from functools import partial
from types import SimpleNamespace

from ..common.geometry import Point
from ..common.vehicle import Footprint
from ..wp3_manoeuvre.reverse_parking import reverse_entries
from ..wp4_evaluation import offline_decisions
from ..wp5_mapping.occupancy import OccupancySnapshot


def final_only(grid, pose, footprint, margin):
    occupied, observed = grid.area(pose, footprint.bounds(margin, parked=True))
    return not occupied and observed >= 0.94


def full_path(grid, pose, footprint, margin, *, radius):
    return final_only(grid, pose, footprint, margin) and (
        next(reverse_entries(grid, pose, footprint, radius, margin), None) is not None)


def methods(settings):
    return {"final_only": final_only,
            "full_path": partial(full_path, radius=settings["planning_radius_m"])}


CODE = SimpleNamespace(footprint=Footprint.from_robot, pose=lambda x, y, yaw: Point(x, y, yaw, 0),
                       snapshot=OccupancySnapshot, methods=methods)


def main(argv=None):
    offline_decisions.main(CODE, argv)
