"""Check live laser returns against a short braking sweep of the vehicle."""

from dataclasses import dataclass
import math

import numpy as np

from ..common.geometry import to_local


@dataclass(frozen=True)
class GuardResult:
    clear: bool
    reason: str
    clearance_m: float


class LidarGuard:
    def __init__(self, vehicle, margin=.05, reaction_s=.3, braking=.45, max_age_s=.45):
        self.vehicle = vehicle
        self.margin, self.reaction_s, self.braking, self.max_age_s = margin,reaction_s,braking,max_age_s

    def check(self, points, stamps, now, measured_speed, command, contact=False):
        if contact:
            return GuardResult(False,'contact',0.)
        if len(stamps) != 3 or any(not math.isfinite(t) or not 0 <= now-t <= self.max_age_s for t in stamps):
            return GuardResult(False,'stale_lidar',0.)
        points = np.asarray(points,dtype=float).reshape(-1,2)
        if not np.isfinite(points).all():
            return GuardResult(False,'invalid_lidar',0.)
        speed = max(abs(measured_speed),abs(command.speed))
        direction = math.copysign(1.,measured_speed if abs(measured_speed) > .025 else command.speed or 1.)
        curvature = math.tan(command.steering)/self.vehicle.wheelbase
        travel = self.reaction_s*speed+speed*speed/(2*self.braking)
        width = self.vehicle.half_width
        clearance = math.inf
        for d in np.linspace(0.,travel,max(2,math.ceil(travel/.06)+1)):
            s = direction*d
            angle = s*curvature
            pose = (s,0.,0.) if abs(curvature) < 1e-8 else (
                math.sin(angle)/curvature,(1-math.cos(angle))/curvature,angle)
            local = to_local(pose,points)
            dx = np.maximum(np.maximum(-self.vehicle.rear-local[:,0],local[:,0]-self.vehicle.front),0.)
            dy = np.maximum(np.abs(local[:,1])-width,0.)
            if len(points):clearance = min(clearance,float(np.hypot(dx,dy).min()))
            inside = ((local[:,0] >= -self.vehicle.rear-self.margin)
                      & (local[:,0] <= self.vehicle.front+self.margin)
                      & (np.abs(local[:,1]) <= width+self.margin))
            if abs(command.steering) > .08:
                axle_band = max(.3,self.vehicle.front-self.vehicle.wheelbase)
                inside |= ((local[:,0] >= self.vehicle.wheelbase-axle_band-self.margin)
                           & (local[:,0] <= self.vehicle.front+self.margin)
                           & (np.abs(local[:,1]) <= self.vehicle.steered_half_width+self.margin))
            if inside.any():return GuardResult(False,'braking_sweep_obstructed',clearance)
        return GuardResult(True,'clear',clearance)
