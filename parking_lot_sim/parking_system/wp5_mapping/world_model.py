"""Online occupancy evidence, SLAM fusion, alignment and survey-goal coordinator (WP5)."""

import math

import numpy as np

from ..common.geometry import aligned_aisle, distance, wrap
from ..common.survey import active_survey_blockages
from .exploration import local_survey_path, survey_goals
from .localization import (CourseLocalization, ScanLikelihood, bounded_particle_alignment,
                           localization_hits)
from .occupancy import OccupancyEvidence, OccupancySnapshot, scan_rays


class WorldModel:
    """Stateful ROS-free coordinator for WP5 mapping, localisation and exploration goals."""

    def __init__(self, grid_resolution, scan_topics, localization_offset=(0.0, 0.0, 0.0)):
        self.scan_topics = tuple(scan_topics)
        self.layers = {topic: OccupancyEvidence(grid_resolution) for topic in self.scan_topics}
        self.scan_stamps = {}
        self.low_parking_scans = {}
        self.axis_vote = 0j
        self.slam_map = None
        self.slam_map_time = -math.inf
        self.slam_alignment = None
        # True when scans are inserted in the SLAM map frame, so the SLAM map
        # needs no odom-to-map alignment when it fills unseen cells.
        self.grid_in_map_frame = False
        self.snapshot_key = None
        self.cached_grid = None
        self.localization = None
        self.localization_offset = list(localization_offset)
        self.localization_stamp = -math.inf
        self.localization_report = -math.inf
        self.localized_at = -math.inf
        self.localization_streak = 0
        # Particle cluster mass and scan-match score from the latest localisation update.
        self.localization_quality = (0.0, 0.0)
        self.next_model_refresh = -math.inf
        self.using_particle_pose = False
        self.navigation_alignment = None
        self.survey_trace = []

    def record_slam_map(self, data, width, height, resolution, origin, now):
        self.slam_map = (data, width, height, resolution, origin)
        self.slam_map_time = now

    def has_fresh_slam_map(self, now, max_age=8.0):
        return self.slam_map is not None and now-self.slam_map_time <= max_age

    def has_fresh_scans(self, now, max_age=1.00):
        return all(topic in self.scan_stamps and 0 <= now-self.scan_stamps[topic] < max_age
                   for topic in self.scan_topics)

    def insert_scan(self, topic, stamp, scan, pose, *, exploration, axis_voter):
        primary = self.scan_topics[0]
        rays = list(scan_rays(scan, pose, 18.0 if topic == primary else 6.0))
        if len(rays) < 0.65*len(scan.ranges) or not rays:
            return False
        self.layers[topic].insert((pose.x, pose.y), rays)
        if topic == primary:
            self.axis_vote = self.axis_vote*0.97+axis_voter(rays)
        elif exploration:
            self.low_parking_scans[topic] = (scan, pose)
        self.scan_stamps[topic] = stamp
        return True

    def low_wall_scans(self, max_range=12.0):
        return (scan_rays(scan, origin, max_range) for scan, origin in self.low_parking_scans.values())

    def merge_slam_evidence(self, grid):
        if grid is None or self.slam_alignment is None or self.slam_map is None:
            return grid
        raw_data, width, height, slam_res, (origin_x, origin_y, _) = self.slam_map
        ox, oy, heading = (0.0, 0.0, 0.0) if self.grid_in_map_frame else self.slam_alignment
        c, s = math.cos(heading), math.sin(heading)
        y, x = np.nonzero(~grid.seen)
        px = (x+grid.origin[0]+0.5)*grid.resolution
        py = (y+grid.origin[1]+0.5)*grid.resolution
        mx = np.floor((ox+c*px-s*py-origin_x)/slam_res).astype(int)
        my = np.floor((oy+s*px+c*py-origin_y)/slam_res).astype(int)
        valid = (mx >= 0) & (mx < width) & (my >= 0) & (my < height)
        slam = np.asarray(raw_data, dtype=np.int8).reshape(height, width)
        observed = np.full(len(x), -1, dtype=np.int8)
        observed[valid] = slam[my[valid], mx[valid]]
        known = (observed == 0) | (observed >= 65)
        grid.odds[y[known], x[known]] = np.where(observed[known] == 0, -4, 8)
        grid.seen[y[known], x[known]] = True
        occupied = grid.odds >= 4
        holes = np.zeros_like(occupied)
        holes[:, 1:-1] |= occupied[:, :-2] & occupied[:, 2:]
        holes[1:-1, :] |= occupied[:-2, :] & occupied[2:, :]
        grid.odds[holes], grid.seen[holes] = 8, True
        return OccupancySnapshot(grid.resolution, grid.origin, grid.odds, grid.seen, grid.ground, grid.tall)

    def snapshot(self, *, exploration):
        primary = self.scan_topics[0]
        low_topics = self.scan_topics[1:]
        if exploration:
            key = tuple(self.scan_stamps.values())
            if key != self.snapshot_key:
                self.snapshot_key = key
                self.cached_grid = self.merge_slam_evidence(
                    self.layers[primary].snapshot((self.layers[topic] for topic in low_topics),
                                                  ground_coverage=True))
            return self.cached_grid
        # Ground coverage lets open_through() tell a curb-backed bay, whose curb the
        # 1.15 m /scan sees over, from a real through-lane; scenario starts need it too.
        return self.layers[primary].snapshot((self.layers[topic] for topic in low_topics),
                                             ground_coverage=True)

    @staticmethod
    def planning_costs(grid):
        data = np.full(grid.odds.shape, -1, dtype=np.int8)
        data[grid.free], data[grid.occupied] = 0, 100
        return data.ravel().tolist()

    def record_survey_pose(self, pose):
        if not self.survey_trace or distance(pose, self.survey_trace[-1]) >= 0.20:
            self.survey_trace.append(pose)

    def apply_localization_model(self, model, slam_alignment, *, allow_swap):
        if self.localization is None:
            self.localization = CourseLocalization(model, slam_alignment, self.localization_offset)
            return ("markov_localization_started", {
                "initial_offset": self.localization_offset,
                "map_size": list(reversed(model.data.shape)),
                "map_resolution_m": model.resolution,
            })
        if allow_swap:
            self.localization.model = model
        return None

    def should_refresh_model(self, pose, now, *, busy):
        if now < self.next_model_refresh or busy:
            return False
        first_pose = self.survey_trace[0] if self.survey_trace else pose
        if self.localization is None and distance(first_pose, pose) < 6.0:
            return False
        self.next_model_refresh = now+8.0
        return True

    def build_likelihood_args(self):
        return ScanLikelihood.from_map, self.slam_map

    def update_localization_scan(self, stamp, scan, pose):
        if self.localization is None:
            return None
        self.localization_stamp = stamp
        hits = localization_hits(scan)
        if len(hits) < 12:
            if stamp-self.localization_report > 3.0:
                self.localization_report = stamp
                return ("localization_waiting_for_laser_hits", {"valid_hits": len(hits)}, None)
            return None
        was_ready = self.localization.alignment is not None
        event, estimate, mass, match = self.localization.update(pose, hits)
        self.localization_quality = (mass, match)
        particles_sample = None
        if event == "particle_tracking":
            self.localized_at = stamp
            self.localization_streak += 1
            particles_sample = self.localization.particles.states[::4]
        else:
            self.localization_streak = 0
        payload = None
        if (event in ("markov_initialized_particles", "particle_relocalizing")
                or (not was_ready and event == "particle_tracking") or stamp-self.localization_report > 2.0):
            self.localization_report = stamp
            payload = {
                "sensor_stamp": stamp,
                "map_laser_pose": estimate,
                "odom_laser_pose": [pose.x, pose.y, pose.yaw],
                "cluster_mass": mass,
                "scan_match": match,
                "active_map_from_odom": self.localization.alignment,
            }
        return (event, payload, particles_sample)

    def update_alignment(self, pose, now, slam_alignment):
        self.slam_alignment = slam_alignment
        particle_alignment = self.localization.alignment if self.localization is not None else None
        ready = (particle_alignment is not None and now-self.localized_at <= 1.6
                 and (self.using_particle_pose or self.localization_streak >= 3))
        events = []
        if ready and not self.using_particle_pose:
            events.append(("particle_pose_enabled_for_navigation", {"map_from_odom": particle_alignment}))
        elif not ready and self.using_particle_pose:
            events.append(("particle_pose_unavailable", {}))
        self.using_particle_pose = ready
        self.navigation_alignment = (bounded_particle_alignment(pose, slam_alignment, particle_alignment)
                                     if ready else slam_alignment)
        return ready, events

    def scenario_survey_goals(self, grid, pose, footprint, visited, rejected_timed, now):
        rejected = [goal for goal, stamp in rejected_timed if now-stamp < 20]
        return survey_goals(grid, pose, footprint, visited[-35:], rejected)

    active_survey_blockages = staticmethod(active_survey_blockages)

    def exploration_survey_goals(self, grid, pose, footprint, settings, survey_blockages,
                                 survey_failures, bay_candidates, *, audit, now=None):
        active_blockages = self.active_survey_blockages(survey_blockages, now)
        rejected = [entry[0] for entry in active_blockages]
        history = self.survey_trace[::8]
        goals = survey_goals(grid, pose, footprint, history, rejected,
                             prefer_frontier=True, axis_vote=self.axis_vote)
        # Near a blockage, offer Nav2 a pose already reachable by a short
        # forward curve. This keeps the next goal out of a long turning shunt.
        if survey_failures or abs(wrap(pose.yaw-aligned_aisle(pose.yaw, self.axis_vote))) > 0.20:
            curve = local_survey_path(grid, pose, footprint, settings["planning_radius_m"],
                                      settings["exploration_survey_margin_m"],
                                      self.axis_vote, history, rejected, audit=audit,
                                      require_ground=True)
            if curve:
                goals.insert(0, curve[-1])
        return [goal for goal in goals if all(distance(goal, old) >= 2.0 for old in history)
                and all(distance(goal, bay) >= 2.8 for bay in bay_candidates)]
