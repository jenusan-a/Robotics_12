"""Pure pursuit of rear-axle paths with explicit forward/reverse legs."""

from dataclasses import dataclass
import math

import numpy as np

from ..common.geometry import to_local, wrap


@dataclass(frozen=True)
class PathLeg:
    direction: int
    points: tuple

    def __post_init__(self):
        if self.direction not in (-1, 1) or len(self.points) < 2:
            raise ValueError("Each leg needs a direction (+1/-1) and at least two poses")
        if any(len(p) != 3 or not all(math.isfinite(x) for x in p) for p in self.points):
            raise ValueError("Path points must be finite (x, y, yaw) rear-axle poses")
        if any(math.dist(a[:2], b[:2]) <= 1e-6 for a,b in zip(self.points,self.points[1:])):
            raise ValueError("Repeated consecutive points are not allowed")


@dataclass(frozen=True)
class TrackerConfig:
    forward_speed: float = .7
    reverse_speed: float = .35
    lookahead_m: float = .8
    acceleration: float = .35
    deceleration: float = .5
    position_tolerance_m: float = .09
    heading_tolerance_rad: float = .10
    stopped_speed: float = .025
    gear_hold_s: float = .35
    maximum_deviation_m: float = .8
    maximum_dt_s: float = .15

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in vars(self).values()):
            raise ValueError("Tracker limits must be finite and positive")


@dataclass(frozen=True)
class TrackingCommand:
    speed: float = 0.
    yaw_rate: float = 0.
    steering: float = 0.
    status: str = 'running'
    reason: str = ''
    remaining_m: float = 0.
    leg_index: int = 0


class PurePursuitTracker:
    def __init__(self, vehicle, config=None):
        self.vehicle, self.config = vehicle, config or TrackerConfig()
        self.legs = ()
        self.index = 0
        self.progress = self.issued = 0.
        self.last_time = self.stopped_since = None
        self.finishing = False
        self.failure = None
        self.complete = False

    def load(self, legs):
        legs = tuple(legs)
        if not legs:
            raise ValueError("A path must contain at least one leg")
        for leg in legs:
            for a,b in zip(leg.points,leg.points[1:]):
                if abs(wrap(b[2]-a[2]))/math.dist(a[:2],b[:2]) > 1.02/self.vehicle.min_radius:
                    raise ValueError("Path curvature exceeds the steering limit")
        for a,b in zip(legs,legs[1:]):
            if math.dist(a.points[-1][:2], b.points[0][:2]) > self.config.position_tolerance_m:
                raise ValueError("Leg endpoints must connect")
            if abs(wrap(a.points[-1][2]-b.points[0][2])) > self.config.heading_tolerance_rad:
                raise ValueError("Vehicle heading must remain continuous at a gear change")
        self.__init__(self.vehicle, self.config)
        self.legs = legs
        self._prepare()

    def _prepare(self):
        self.points = np.asarray(self.legs[self.index].points)
        self.lengths = np.linalg.norm(np.diff(self.points[:,:2],axis=0),axis=1)
        self.arc = np.r_[0.,np.cumsum(self.lengths)]
        self.progress = 0.
        self.finishing = False
        self.stopped_since = None

    def hold(self, now):
        self.issued = 0.
        self.last_time = now
        self.stopped_since = None
        return TrackingCommand(reason='external_hold', leg_index=self.index)

    def _nearest(self, pose):
        start = max(0,int(np.searchsorted(self.arc,self.progress)-1))
        end = min(len(self.lengths),int(np.searchsorted(
            self.arc,self.progress+max(2.,3*self.config.lookahead_m)))+1)
        a,b = self.points[start:end,:2],self.points[start+1:end+1,:2]
        delta = b-a
        fractions = np.clip(np.sum((np.asarray(pose[:2])-a)*delta,axis=1)/self.lengths[start:end]**2,0.,1.)
        projections = a+fractions[:,None]*delta
        distances = np.linalg.norm(projections-np.asarray(pose[:2]),axis=1)
        i = int(np.argmin(distances))
        self.progress = max(self.progress,float(self.arc[start+i]+fractions[i]*self.lengths[start+i]))
        return float(distances[i])

    def step(self, pose, measured_speed, now):
        cfg = self.config
        if self.failure:
            return TrackingCommand(status='failed',reason=self.failure,leg_index=self.index)
        if self.complete:
            return TrackingCommand(status='complete',leg_index=self.index)
        if not self.legs:
            return TrackingCommand(reason='no_path')
        if (len(pose) != 3 or not all(math.isfinite(x) for x in (*pose,measured_speed,now))
                or (self.last_time is not None and now < self.last_time)):
            self.failure = 'invalid_pose_or_time'
            return TrackingCommand(status='failed',reason=self.failure,leg_index=self.index)
        dt = 0. if self.last_time is None else min(cfg.maximum_dt_s,now-self.last_time)
        self.last_time = now
        deviation = self._nearest(pose)
        remaining = max(0.,float(self.arc[-1]-self.progress))
        end_distance = math.dist(pose[:2],self.points[-1,:2])
        heading_error = abs(wrap(pose[2]-self.points[-1,2]))
        if deviation > cfg.maximum_deviation_m:
            self.failure = 'path_deviation'
        if self.progress >= self.arc[-1]-.01 and end_distance > cfg.position_tolerance_m*2:
            self.failure = 'endpoint_overshoot'
        if self.failure:
            return TrackingCommand(status='failed',reason=self.failure,leg_index=self.index)
        if end_distance <= cfg.position_tolerance_m:
            self.finishing = True
        if self.finishing:
            self.issued = 0.
            if abs(measured_speed) > cfg.stopped_speed:
                self.stopped_since = None
            else:
                self.stopped_since = now if self.stopped_since is None else self.stopped_since
                if now-self.stopped_since >= cfg.gear_hold_s:
                    if heading_error > cfg.heading_tolerance_rad:
                        self.failure = 'endpoint_heading_error'
                        return TrackingCommand(status='failed',reason=self.failure,leg_index=self.index)
                    if self.index+1 == len(self.legs):
                        self.complete = True
                        return TrackingCommand(status='complete',leg_index=self.index)
                    self.index += 1
                    self._prepare()
            return TrackingCommand(reason='stopping_at_leg_end',remaining_m=remaining,leg_index=self.index)
        direction = self.legs[self.index].direction
        if measured_speed*direction < -cfg.stopped_speed:
            self.issued = 0.
            return TrackingCommand(reason='waiting_for_correct_direction',leg_index=self.index)
        target_arc = min(self.arc[-1],self.progress+cfg.lookahead_m)
        j = min(len(self.lengths)-1,max(0,int(np.searchsorted(self.arc,target_arc)-1)))
        f = (target_arc-self.arc[j])/self.lengths[j]
        target = self.points[j,:2]+f*(self.points[j+1,:2]-self.points[j,:2])
        local = to_local(pose,[target])[0]
        curvature = 2*local[1]/max(float(local@local),1e-6)
        curvature = float(np.clip(curvature,-1/self.vehicle.min_radius,1/self.vehicle.min_radius))
        cruise = cfg.forward_speed if direction > 0 else cfg.reverse_speed
        desired = min(cruise,math.sqrt(2*cfg.deceleration*max(0.,remaining-cfg.position_tolerance_m*.5)))
        previous = abs(self.issued)
        speed = min(desired,previous+cfg.acceleration*dt) if desired > previous else max(desired,previous-cfg.deceleration*dt)
        self.issued = direction*speed
        return TrackingCommand(self.issued,self.issued*curvature,math.atan(self.vehicle.wheelbase*curvature),
                               remaining_m=remaining,leg_index=self.index)
