"""Generate and audit a known-scene S2 fixture; this is not an online planner."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from ..common.geometry import Vehicle, to_world
from .tracker import PathLeg


def rectangle(pose, back, front, half_width):
    return to_world(pose,[(-back,-half_width),(front,-half_width),(front,half_width),(-back,half_width)])


def overlaps(a,b):
    for polygon in (a,b):
        for p,q in zip(polygon,np.roll(polygon,-1,axis=0)):
            axis = np.array([q[1]-p[1],p[0]-q[0]])
            if (a@axis).max() <= (b@axis).min() or (b@axis).max() <= (a@axis).min():return False
    return True


def scene_obstacles(root):
    truth = json.loads((root/'config/scene_ground_truth.json').read_text())
    design = json.loads((root/'config/lot_design.json').read_text())
    boxes = []
    for bay in truth['bays']:
        car = bay['car']
        length,width,_ = car['envelope_m']
        boxes.append(rectangle((*car['position_m'][:2],car['yaw_rad']),length/2,length/2,width/2))
    for obstacle in truth['obstacles']:
        length,width,_ = obstacle['size_m']
        boxes.append(rectangle((*obstacle['centre_m'],obstacle['yaw_rad']),length/2,length/2,width/2))
    x0,y0,x1,y1 = design['outer_bounds_xyxy_m']
    t = design['wall_thickness_m']+design['curb_width_m']
    for y in (y0,y1):boxes.append(rectangle(((x0+x1)/2,y,0.),(x1-x0)/2,(x1-x0)/2,t/2))
    for x in (x0,x1):boxes.append(rectangle((x,(y0+y1)/2,math.pi/2),(y1-y0)/2,(y1-y0)/2,t/2))
    return boxes


def audit(legs, vehicle, obstacles, margin=.04):
    for leg in legs:
        for i,point in enumerate(leg.points):
            a,b = leg.points[max(0,i-1)],leg.points[min(len(leg.points)-1,i+1)]
            turning = abs(a[2]-b[2]) > .001
            width = vehicle.steered_half_width if turning else vehicle.half_width
            body = rectangle(point,vehicle.rear+margin,vehicle.front+margin,width+margin)
            if any(overlaps(body,obstacle) for obstacle in obstacles):
                raise ValueError(f'Fixture sweep collides at {point}')


def generate_s2(root, radius=4.2, step=.04):
    root = Path(root)
    vehicle = Vehicle.load(root/'config/limo.json')
    if radius < vehicle.min_radius:raise ValueError('Curve exceeds steering limit')
    truth = json.loads((root/'config/scene_ground_truth.json').read_text())
    scenario = next(c for c in truth['scenarios'] if c['id'] == 'S2')
    x0,y0,yaw = scenario['spawn_rear_axle']
    bay_y = scenario['center_m'][1]
    goal_y = bay_y-(vehicle.front-vehicle.rear)/2
    approach_offset = .75
    forward = []
    for x in np.linspace(x0,radius,math.ceil((radius-x0)/step)+1):
        t = (x-x0)/(radius-x0)
        y = y0+approach_offset*(10*t**3-15*t**4+6*t**5)
        slope = approach_offset*(30*t**2-60*t**3+30*t**4)/(radius-x0)
        forward.append((float(x),float(y),math.atan(slope)))
    curve_y = y0+approach_offset
    angles = np.linspace(0.,math.pi/2,math.ceil(radius*math.pi/2/step)+1)
    reverse = [(float(radius-radius*math.sin(a)),float(curve_y-radius+radius*math.cos(a)),float(a)) for a in angles]
    end_y = reverse[-1][1]
    if goal_y >= end_y:raise ValueError('No straight final section available')
    reverse.extend((0.,float(y),math.pi/2) for y in np.linspace(end_y,goal_y,math.ceil((end_y-goal_y)/step)+1)[1:])
    legs = (PathLeg(1,tuple(forward)),PathLeg(-1,tuple(reverse)))
    audit(legs,vehicle,scene_obstacles(root))
    return dict(mode='known_scene_tracking_fixture',frame='world',case='S2',
                start_rear_axle=scenario['spawn_rear_axle'],
                model_start=scenario['spawn_model_x_y_yaw_deg'],
                goal=list(reverse[-1]),radius_m=radius,static_audit_margin_m=.04,
                world_sha256=hashlib.sha256((root/'worlds/parking_lot.sdf').read_bytes()).hexdigest(),
                legs=[dict(direction=leg.direction,points=leg.points) for leg in legs])
