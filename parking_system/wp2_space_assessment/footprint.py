def needed_width(vehicle, cfg):
    """Narrowest opening the robot can enter: the steered-tyre envelope plus a margin each side."""
    return 2*vehicle.steered_half_width + 2*cfg["entry_margin_m"]


def final_pose_check(grid, bay, vehicle, cfg):
    """Whether the robot fits when parked at bay.goal.

    Fills the footprint, widened by side_margin_m on both sides and the rear, with
    test points and looks each up in the map. Fits when no point is occupied and at
    least min_free_fraction of them are known free, so a bay the lidar has not seen
    well enough does not pass. Returns (fits, occupied point count, free fraction).
    """
    m = cfg["side_margin_m"]
    body = grid.rectangle(bay.goal, -vehicle.rear - m, vehicle.front,
                          -vehicle.half_width - m, vehicle.half_width + m)
    occupied, free = grid.summary(body)
    return occupied == 0 and free >= cfg["min_free_fraction"], occupied, free
