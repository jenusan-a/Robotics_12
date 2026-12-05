"""Footprint, clearance and entry checks that decide whether a candidate space is usable."""

import math

import numpy as np

from ..common.geometry import Point, inverse, motion, transform, wrap


def crosses_surveyed_aisle(point, footprint, survey_trace):
    """Detect a known passage along the proposed parking direction."""
    c, s = math.cos(point.yaw), math.sin(point.yaw)
    parallel = math.cos(math.radians(25))
    reaches_rear = crosses_body = reaches_front = False
    for pose in survey_trace:
        if abs(math.cos(pose.yaw-point.yaw)) < parallel:
            continue
        dx, dy = pose.x-point.x, pose.y-point.y
        if abs(-s*dx+c*dy) > footprint.parked_half_width:
            continue
        along = c*dx+s*dy
        reaches_rear |= footprint.back-1.2 <= along <= footprint.back-0.20
        crosses_body |= footprint.back+0.45 <= along <= footprint.front-0.45
        reaches_front |= footprint.front+0.20 <= along <= footprint.front+1.2
        if reaches_rear and crosses_body and reaches_front:
            return True
    return False

def measured_entry_width(grid, anchor):
    """Find the narrowest observed cross-section bracketed by returns."""
    origins = (anchor.x, anchor.y, anchor.yaw)
    step = grid.resolution
    half_samples = math.floor(4.2/step)
    widths = []
    # Probe the mouth and its approach, before the final footprint area.
    for depth in np.arange(2.0, 4.25, step):
        section = [grid.at(transform(Point(i*step, -depth, 0, 0), origins))
                   for i in range(-half_samples, half_samples+1)]
        left = next((i for i in range(half_samples-1, -1, -1) if section[i] >= 4), None)
        right = next((i for i in range(half_samples+1, len(section)) if section[i] >= 4), None)
        if left is None or right is None:
            continue
        gap = section[left+1:right]
        if sum(value <= -2 for value in gap) >= 0.70*len(gap):
            widths.append(len(gap)*step)
    # Require two observed sections to avoid relying on one stray cell.
    return sorted(widths)[1] if len(widths) >= 2 else None

def slot_score(grid, point, footprint, margin, survey_trace=()):
    if grid.at(point) > -2:
        return None
    occupied, free = grid.area(point, footprint.bounds(margin, parked=True))
    if occupied or free < 0.94:
        return None
    origin = (point.x, point.y, point.yaw)
    supports, shoulders = [], []
    for side in (-1, 1):
        nearest = next(
            (offset for offset in (0.85, 1.65, 2.45, 3.25, 4.05)
             if grid.area(transform(Point(0.30, side*(footprint.parked_half_width+offset), 0, 0),
                                     origin), (-0.58, 0.95, 0.52))[0]), None)
        if nearest is None:
            return None
        supports.append(nearest)
        flank = side*(footprint.parked_half_width+nearest)
        # Require observable lane-facing ends. Otherwise a long wall
        # alongside a single parked car can look like a whole parking bay.
        leading = next(
            (float(offset) for offset in np.arange(1.60, -0.60, -0.20)
             if grid.area(transform(Point(footprint.front+offset, flank, 0, 0), origin),
                          (-0.08, 0.08, 0.50))[0]), None)
        if leading is None or not -0.15 <= leading <= 1.20:
            return None
        # A perpendicular bay is bracketed by relatively long side surfaces.
        # A short car end viewed from a cross-aisle does not supply that
        # evidence. Allow small gaps for wheels and partial lidar occlusion.
        skips, side_length = 0, 0.0
        for length in np.arange(0.20, 3.01, 0.20):
            sample = transform(Point(footprint.front+leading-length, flank, 0, 0), origin)
            if grid.area(sample, (-0.11, 0.11, 0.53))[0]:
                side_length = length
                skips = 0
            else:
                skips += 1
                if skips == 3:
                    break
        if side_length < 2.19:
            return None
        shoulders.append(leading)
    if abs(shoulders[0]-shoulders[1]) > 1.0:
        return None
    # The two facing rows of a travel aisle can look like slot neighbors.
    # A known free run-out at both ends, or a previously driven through
    # route, excludes the space even when the footprint and parking path fit.
    if open_through(grid, point, footprint) or crosses_surveyed_aisle(point, footprint, survey_trace):
        return None
    return free-0.023*abs(supports[0]-supports[1])

def open_through(grid, point, footprint):
    extensions = ((footprint.back-2.3, footprint.back), (footprint.front, footprint.front+2.3))
    for back, front in extensions:
        occupied, observed = grid.area(point, (back, front, footprint.parked_half_width))
        if occupied or observed < 0.94:
            return False
    # A high beam can see over a curb. Classify a through lane only when the
    # far reaches on both sides also have near-ground free-space evidence.
    return all(grid.has_ground_observation(motion(point, distance, 0))
               for distance in (footprint.back-2.0, footprint.front+2.0))

def surveyed_bay_score(grid, point, footprint, margin, survey_trace=()):
    """Recognize a surveyed perpendicular bay when flank ends are partly hidden."""
    occupied, free = grid.area(point, footprint.bounds(margin, parked=True))
    if occupied or free < 0.94 or crosses_surveyed_aisle(point, footprint, survey_trace):
        return None
    origin = (point.x, point.y, point.yaw)
    near = footprint.parked_half_width+0.45
    far = near+3.45
    for side in (-1, 1):
        supported = sum(grid.area(
            transform(Point(float(longitudinal), side*(near+far)/2, 0, 0), origin),
            (-0.18, 0.18, (far-near)/2))[0]
            for longitudinal in np.arange(-0.50, footprint.front+0.32, 0.40))
        if supported < 5:
            return None
    return free

def exploration_bay_score(grid, point, footprint, margin, survey_trace=()):
    score = slot_score(grid, point, footprint, margin, survey_trace)
    if score is not None:
        return score
    if open_through(grid, point, footprint):
        return None
    return surveyed_bay_score(grid, point, footprint, margin, survey_trace)

BAY_FRONT_SETBACK_M = 0.17

def measure_opening(grid, mouth, width, footprint, margin, *, audit):
    """Measure perpendicular footprints and straight reverse probes on the live map.

    `audit` is the swept-path check (WP3 audit_path), supplied by the caller.
    """
    required = 2*(footprint.parked_half_width+margin)
    # Allow a cell of width uncertainty at either edge before asserting a rejection.
    if width+2*grid.resolution < required:
        return "entrance_too_narrow", {"required_width_m": required}

    reach = max(0.0, (width-required)/2)
    bounds = footprint.bounds(margin, parked=True)
    frame = (mouth.x, mouth.y, mouth.yaw)
    final_count = known_final = blocked_final = clear_sweeps = blocked_sweeps = 0
    for offset in np.linspace(-reach, reach, max(1, math.ceil(2*reach/0.35)+1)):
        for depth in (footprint.front+0.18, footprint.front+0.53, footprint.front+0.88):
            final = transform(Point(-depth, offset, 0, 0), frame)
            final_count += 1
            occupied, free = grid.area(final, bounds)
            blocked_final += occupied
            if occupied or free < 0.94:
                continue
            known_final += 1
            entry = transform(Point(-footprint.back+0.25, offset, 0, 0), frame)
            legs = [(-1, [entry, final])]
            conflict = audit(grid, legs, footprint, margin, strict=True)
            if conflict == "unobserved_sweep":
                conflict = audit(grid, legs, footprint, margin) or conflict
            blocked_sweeps += conflict == "occupied_sweep"
            clear_sweeps += conflict is None
            if clear_sweeps:
                break
        if clear_sweeps:
            break
    samples = {"required_width_m": required, "final_samples": final_count, "final_blocked": blocked_final,
               "final_clear": known_final, "straight_sweeps_blocked": blocked_sweeps}
    if clear_sweeps:
        return "straight_probe_clear", samples
    if blocked_final == final_count:
        return "perpendicular_footprints_blocked", samples
    if blocked_final+known_final == final_count and blocked_sweeps == known_final:
        return "straight_reverse_probes_blocked", samples
    return "insufficient_observation", samples

def observed_parking_pose(grid, bay, footprint, margin, survey_trace):
    """Find a perpendicular stop with reserve clearance around the detected bay center."""
    origin = (bay.x, bay.y, bay.yaw)
    bounds = footprint.bounds(margin+0.14, parked=True)
    for depth, lateral in ((0, 0), (-0.32, 0), (0.32, 0), (0, -0.32), (0, 0.32)):
        target = transform(Point(depth, lateral, 0, 0), origin)
        occupied, free = grid.area(target, bounds)
        if (not occupied and free >= 0.94 and not open_through(grid, target, footprint)
                and not crosses_surveyed_aisle(target, footprint, survey_trace)):
            return target
    return None

def observed_back_wall_heading(target, footprint, scans):
    """Return the outward normal of a continuous low-scan return behind the bay."""
    best_span, heading = 2.2, None
    c, s = math.cos(target.yaw), math.sin(target.yaw)
    for scan in scans:
        offsets = np.asarray([(x-target.x, y-target.y) for x, y, hit in scan if hit]).reshape(-1, 2)
        local = offsets @ np.array([[c, -s], [s, c]])
        depth, across = local.T
        points = local[(footprint.back-3.5 <= depth) & (depth <= footprint.back-0.25)
                       & (abs(across) <= 2.8)]
        breaks = np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.60)+1
        for segment in np.split(points, breaks):
            if len(segment) < 7:
                continue
            depth, across = segment.T
            span = np.ptp(across)
            if span <= best_span or min(across) > -0.6 or max(across) < 0.6:
                continue
            u, v = across-across.mean(), depth-depth.mean()
            slope = np.dot(u, v)/np.dot(u, u)
            correction = -math.atan(slope)
            if abs(correction) <= math.radians(8) and np.max(abs(v-slope*u)) <= 0.06:
                best_span, heading = span, wrap(target.yaw+correction)
    return heading

def behind_observed_bay_mouth(pose, bay, footprint):
    """Check whether the full vehicle has crossed the inferred bay entrance."""
    relative = transform(pose, inverse((bay.x, bay.y, bay.yaw)))
    c, s = math.cos(relative.yaw), math.sin(relative.yaw)
    front = relative.x+max(c*footprint.front, c*footprint.back)+abs(s)*footprint.half_width
    return front <= footprint.front+BAY_FRONT_SETBACK_M

def tapered_bay_rejection(opening_fits, rear_checks, rear_occupied, fitting_poses, occupied_sweeps):
    """Report only the geometry supported by this inspection's measurements."""
    obstructed = fitting_poses > 0 and occupied_sweeps == fitting_poses
    if opening_fits and rear_occupied > 0 and (obstructed or rear_occupied == rear_checks):
        return "Rejected | Opening wide enough; obstacles restrict rear clearance"
    if obstructed:
        if opening_fits:
            return "Rejected | Opening wide enough; entry sweep hits detected obstacles"
        return "Rejected | Entry sweep hits detected obstacles"
    return "Rejected | No clear reverse path"
