"""Kinematic tracking and braking-sweep checks, separate from Gazebo evidence."""
import math
from pathlib import Path
import unittest

import numpy as np

from parking_system.common.geometry import Vehicle, wrap
from parking_system.wp6_control.demo_path import generate_s2
from parking_system.wp6_control.lidar_guard import LidarGuard
from parking_system.wp6_control.tracker import PathLeg, PurePursuitTracker, TrackerConfig, TrackingCommand

ROOT = Path(__file__).resolve().parents[1]


class TrackerTests(unittest.TestCase):
    def test_s2_curve_finishes_with_bounded_steering_and_stopped_gear_change(self):
        fixture = generate_s2(ROOT)
        legs = tuple(PathLeg(x['direction'],tuple(x['points'])) for x in fixture['legs'])
        vehicle = Vehicle.load()
        tracker = PurePursuitTracker(vehicle)
        tracker.load(legs)
        pose = list(legs[0].points[0])
        dt = .025
        measured = 0.
        switched = False
        previous_leg = 0
        for tick in range(16000):
            cmd = tracker.step(tuple(pose),measured,tick*dt)
            self.assertNotEqual(cmd.status,'failed',cmd.reason)
            self.assertLessEqual(abs(cmd.steering),vehicle.max_steer+1e-9)
            if tracker.index != previous_leg:
                self.assertLessEqual(abs(measured),tracker.config.stopped_speed)
                switched = True
            previous_leg = tracker.index
            measured = cmd.speed
            pose[0] += measured*math.cos(pose[2])*dt
            pose[1] += measured*math.sin(pose[2])*dt
            pose[2] = wrap(pose[2]+cmd.yaw_rate*dt)
            if cmd.status == 'complete':break
        self.assertTrue(switched)
        self.assertEqual(cmd.status,'complete')
        self.assertLessEqual(math.dist(pose[:2],fixture['goal'][:2]),tracker.config.position_tolerance_m)
        self.assertLessEqual(abs(wrap(pose[2]-fixture['goal'][2])),tracker.config.heading_tolerance_rad)

    def test_reverse_yaw_rate_has_the_correct_sign(self):
        vehicle = Vehicle.load()
        r = vehicle.min_radius+.5
        points = tuple((-r*math.sin(a),r*(1-math.cos(a)),-a) for a in np.linspace(0.,.4,20))
        tracker = PurePursuitTracker(vehicle)
        tracker.load((PathLeg(-1,points),))
        tracker.step(points[0],0.,0.)
        cmd = tracker.step(points[0],0.,.1)
        self.assertLess(cmd.speed,0.)
        self.assertLess(cmd.yaw_rate,0.)

    def test_endpoint_slows_and_does_not_complete_while_moving(self):
        cfg = TrackerConfig()
        vehicle = Vehicle.load()
        tracker = PurePursuitTracker(vehicle,cfg)
        tracker.load((PathLeg(1,((0.,0.,0.),(1.,0.,0.))),))
        tracker.step((0.,0.,0.),0.,0.)
        tracker.step((.5,0.,0.),.2,.1)
        cmd = tracker.step((1.,0.,0.),cfg.stopped_speed*2,.2)
        self.assertEqual(cmd.speed,0.)
        self.assertNotEqual(cmd.status,'complete')

    def test_reversal_waits_for_measured_standstill_and_gear_hold(self):
        tracker = PurePursuitTracker(Vehicle.load())
        tracker.load((PathLeg(1,((0.,0.,0.),(1.,0.,0.))),PathLeg(-1,((1.,0.,0.),(0.,0.,0.)))))
        tracker.step((0.,0.,0.),0.,0.)
        moving = tracker.config.stopped_speed*2
        tracker.step((1.,0.,0.),moving,.1)
        tracker.step((1.,0.,0.),moving,1.)
        self.assertEqual(tracker.index,0)
        tracker.step((1.,0.,0.),0.,1.1)
        self.assertEqual(tracker.index,0)
        tracker.step((1.,0.,0.),0.,1.1+tracker.config.gear_hold_s+.01)
        self.assertEqual(tracker.index,1)

    def test_command_speed_decreases_before_endpoint(self):
        tracker = PurePursuitTracker(Vehicle.load())
        tracker.load((PathLeg(1,((0.,0.,0.),(4.,0.,0.))),))
        x = speed = 0.
        history = []
        for tick in range(1000):
            cmd = tracker.step((x,0.,0.),speed,tick*.02)
            history.append((x,cmd.speed))
            speed = cmd.speed
            x += speed*.02
            if cmd.status == 'complete':break
        cruise = max(v for _,v in history)
        approach = [v for position,v in history if position > 4.-tracker.config.position_tolerance_m*2 and v > 0]
        self.assertTrue(approach)
        self.assertLess(max(approach),cruise)

    def test_empty_discontinuous_and_overcurved_paths_are_rejected(self):
        tracker = PurePursuitTracker(Vehicle.load())
        for legs in ((),(PathLeg(1,((0.,0.,0.),(1.,0.,0.))),PathLeg(-1,((4.,0.,0.),(3.,0.,0.)))),
                     (PathLeg(1,((0.,0.,0.),(.01,0.,1.))),)):
            with self.assertRaises(ValueError):tracker.load(legs)

    def test_stale_lidar_and_reverse_obstacles_stop(self):
        vehicle = Vehicle.load()
        guard = LidarGuard(vehicle)
        reverse = TrackingCommand(-.3,0.,0.)
        obstacle = [[-vehicle.rear-.07,0.]]
        self.assertFalse(guard.check(obstacle,[1.,1.,1.],1.,-.3,reverse).clear)
        self.assertFalse(guard.check([], [0.,1.,1.],1.,0.,reverse).clear)
        self.assertTrue(guard.check([[0.,vehicle.half_width+1.]], [1.,1.,1.],1.,0.,reverse).clear)

    def test_steering_width_applies_to_front_wheels_not_rear_body(self):
        vehicle = Vehicle.load()
        guard = LidarGuard(vehicle)
        command = TrackingCommand(0.,0.,vehicle.max_steer)
        lateral = (vehicle.half_width+vehicle.steered_half_width)/2+guard.margin
        self.assertTrue(guard.check([[-vehicle.rear,lateral]],[1.,1.,1.],1.,0.,command).clear)
        self.assertFalse(guard.check([[vehicle.wheelbase,lateral]],[1.,1.,1.],1.,0.,command).clear)


if __name__ == '__main__':unittest.main()
