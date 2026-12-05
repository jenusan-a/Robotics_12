"""Run the WP6 state machine and tracker on an audited, known-scene test path."""
import csv
from copy import deepcopy
from dataclasses import replace
from datetime import datetime, timezone
import hashlib
import json
import math
import signal
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from parking_system.common.geometry import Vehicle, compose, inverse, to_local, wrap
from parking_system.wp1_simulation.ros_io import pose_tuple, scan_points, stamp_seconds, transform_pose
from parking_system.wp2_space_assessment import Bay, Decision
from parking_system.wp6_control import Action, Config, ExecutionFeedback, Observation, ParkingStateMachine, PlanResult
from parking_system.wp6_control.demo_path import audit, rectangle, scene_obstacles
from parking_system.wp6_control.lidar_guard import LidarGuard
from parking_system.wp6_control.tracker import PathLeg, PurePursuitTracker, TrackingCommand

SCAN_TOPICS = ('/scan','/scan_low_front','/scan_low_rear')


def polygon_clearance(body, obstacles):
    polygons = np.asarray(obstacles)
    a,b = polygons,np.roll(polygons,-1,axis=1)
    d = b-a
    f = np.clip(np.sum((body[None,:,None,:]-a[:,None,:,:])*d[:,None,:,:],axis=-1)
                /np.sum(d*d,axis=-1)[:,None,:],0.,1.)
    distance = np.linalg.norm(body[None,:,None,:]-(a[:,None,:,:]+f[:,:,:,None]*d[:,None,:,:]),axis=-1).min()
    a,b = body,np.roll(body,-1,axis=0)
    d = b-a
    f = np.clip(np.sum((polygons[:,:,None,:]-a[None,None,:,:])*d[None,None,:,:],axis=-1)
                /np.sum(d*d,axis=-1)[None,None,:],0.,1.)
    return float(min(distance,np.linalg.norm(polygons[:,:,None,:]-(a[None,None,:,:]+f[:,:,:,None]*d[None,None,:,:]),axis=-1).min()))


class TrackingDemo(Node):
    def __init__(self):
        super().__init__('wp6_tracking_demo',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.declare_parameter('path_file','')
        self.declare_parameter('output_root',str(ROOT/'results/tracking'))
        self.document = json.loads(Path(self.get_parameter('path_file').value).read_text())
        if self.document.get('mode') != 'known_scene_tracking_fixture' or self.document.get('frame') != 'world':
            raise ValueError('This runner requires an explicit known-scene world-frame fixture')
        digest = hashlib.sha256((ROOT/'worlds/parking_lot.sdf').read_bytes()).hexdigest()
        if digest != self.document['world_sha256']:raise ValueError('Fixture world version does not match')
        self.vehicle = Vehicle.load()
        self.world_legs = tuple(PathLeg(x['direction'],tuple(tuple(p) for p in x['points'])) for x in self.document['legs'])
        self.obstacles = scene_obstacles(ROOT)
        audit(self.world_legs,self.vehicle,self.obstacles,self.document['static_audit_margin_m'])
        self.machine = ParkingStateMachine(Config(max_age_s=.5,execution_timeout_s=180.))
        self.tracker = PurePursuitTracker(self.vehicle)
        self.guard = LidarGuard(self.vehicle,max_age_s=.5)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.odom = self.truth = None
        self.scans = {}
        self.clouds = {}
        self.contact_count = 0
        self.ready = False
        self.active_id = None
        self.loaded_plan = None
        self.last_sample = -math.inf
        self.previous_now = None
        self.result = None
        self.boot_wall = time.monotonic()
        self.start_sim = None
        self.last_hold = None
        self.publisher = self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Odometry,'/odom',lambda m:setattr(self,'odom',m),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/parking/evaluation_pose',lambda m:setattr(self,'truth',m),qos_profile_sensor_data)
        self.create_subscription(Contacts,'/bumper_contacts',self.on_contact,qos_profile_sensor_data)
        for topic in SCAN_TOPICS:
            self.create_subscription(LaserScan,topic,lambda m,t=topic:self.scans.__setitem__(t,m),qos_profile_sensor_data)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.output = Path(self.get_parameter('output_root').value)/stamp
        self.output.mkdir(parents=True,exist_ok=True)
        self.stream = (self.output/'trace.csv').open('w',newline='')
        self.writer = csv.DictWriter(self.stream,fieldnames=[
            'time_s','phase','reason','odom_x','odom_y','odom_yaw','x_m','y_m','yaw_rad',
            'measured_speed','command_speed','yaw_rate','steering','direction','leg_index',
            'clearance_m','contact','remaining_m'])
        self.writer.writeheader()
        self.event_stream = (self.output/'events.jsonl').open('w')
        self.event_index = 0
        self.create_timer(.05,self.tick)
        self.get_logger().info(f'Tracking evidence: {self.output}')

    def on_contact(self,msg):
        self.contact_count += bool(msg.contacts)

    def zero(self):
        if rclpy.ok():self.publisher.publish(Twist())

    def finish(self,status,reason):
        self.zero()
        if self.result is not None:return
        truth = pose_tuple(self.truth.pose.pose) if self.truth else None
        goal = self.document['goal']
        self.result = dict(status=status,reason=reason,mode=self.document['mode'],
                           goal_world=goal,final_truth=truth,contacts=self.contact_count,
                           position_error_m=math.dist(truth[:2],goal[:2]) if truth else None,
                           heading_error_rad=abs(wrap(truth[2]-goal[2])) if truth else None)
        (self.output/'result.json').write_text(json.dumps(self.result,indent=2))
        self.stream.flush()
        self.event_stream.flush()
        self.get_logger().info(json.dumps(self.result))

    def update_clouds(self):
        for topic,scan in self.scans.items():
            stamp = stamp_seconds(scan.header.stamp)
            if topic in self.clouds and self.clouds[topic][0] == stamp:continue
            ranges = np.asarray(scan.ranges)
            valid = np.isposinf(ranges) | (np.isfinite(ranges)&(ranges >= scan.range_min)&(ranges <= scan.range_max))
            if not len(ranges) or valid.mean() < .65:continue
            try:pose = transform_pose(self.buffer,'odom',scan.header.frame_id,Time.from_msg(scan.header.stamp))
            except TransformException:continue
            self.clouds[topic] = (stamp,scan_points(scan,pose))

    def path_clear(self,points):
        for i,leg in enumerate(self.legs):
            if self.loaded_plan is not None and i < self.tracker.index:continue
            poses = leg.points[::5]
            if self.loaded_plan is not None and i == self.tracker.index:
                start = max(0,int(np.searchsorted(self.tracker.arc,self.tracker.progress))-1)
                poses = leg.points[start::5]
            for pose in poses:
                local = to_local(pose,points)
                if ((local[:,0]>=-self.vehicle.rear-.04)&(local[:,0]<=self.vehicle.front+.04)
                        &(np.abs(local[:,1])<=self.vehicle.half_width+.04)).any():return False
        return True

    def tick(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if self.result is not None:
            self.zero()
            return
        if self.previous_now is not None and now < self.previous_now:
            self.finish('failed','simulation_clock_reset')
            return
        self.previous_now = now
        self.update_clouds()
        if self.odom is None or len(self.clouds) != 3:
            self.zero()
            if time.monotonic()-self.boot_wall > 90:self.finish('failed','startup_timeout')
            return
        pose = pose_tuple(self.odom.pose.pose)
        speed = self.odom.twist.twist.linear.x
        odom_stamp = stamp_seconds(self.odom.header.stamp)
        stamps = [self.clouds[t][0] for t in SCAN_TOPICS]
        points = np.concatenate([self.clouds[t][1] for t in SCAN_TOPICS])
        if not self.ready:
            alignment = compose(pose,inverse(self.document['start_rear_axle']))
            self.legs = tuple(PathLeg(leg.direction,tuple(compose(alignment,p) for p in leg.points)) for leg in self.world_legs)
            goal = compose(alignment,self.document['goal'])
            self.bay = Bay(pose,1,goal,Decision.ACCEPT,id=1)
            self.ready = True
            self.start_sim = now
        tracking = TrackingCommand()
        if self.machine.state.value == 'executing':tracking = self.tracker.step(pose,speed,now)
        if tracking.status == 'failed':
            self.finish('failed',tracking.reason)
            return
        guard_command = tracking
        if self.loaded_plan is not None and self.machine.state.value != 'executing' and not self.tracker.complete:
            guard_command = deepcopy(self.tracker).step(pose,speed,now)
            direction = self.tracker.legs[self.tracker.index].direction
            cruise = self.tracker.config.forward_speed if direction > 0 else self.tracker.config.reverse_speed
            guard_command = replace(guard_command,speed=direction*cruise)
        local_points = to_local(pose,points)
        guard = self.guard.check(local_points,stamps,now,speed,guard_command,self.contact_count > 0)
        safe = guard.clear
        if guard.reason != self.last_hold:
            self.event_stream.write(json.dumps(dict(time_s=now,event='lidar_guard',reason=guard.reason))+'\n')
            self.last_hold = guard.reason
        snapshot_stamp = min(stamps)
        plan_result = None
        if self.machine.state.value == 'planning' and safe:
            clear = self.path_clear(points)
            plan_result = PlanResult(self.machine.request_id,self.bay.id,clear,self.legs,snapshot_stamp,
                                     '' if clear else 'live_returns_in_test_path')
        feedback = ExecutionFeedback(self.active_id,tracking.status) if self.active_id is not None else None
        obs = Observation(now,pose,speed,odom_stamp,snapshot_stamp,snapshot_stamp,safe,
                          bays=(self.bay,),assessment_stamp=snapshot_stamp,
                          plan_result=plan_result,execution=feedback,emergency_stop=self.contact_count > 0)
        command = self.machine.step(obs)
        issued = TrackingCommand()
        if command.cancel_request_id is not None:self.active_id = None
        if command.action == Action.EXECUTE:
            if command.plan is not self.loaded_plan:
                self.tracker.load(command.plan)
                self.loaded_plan = command.plan
                tracking = TrackingCommand()
            self.active_id = command.request_id
            issued = tracking
            msg = Twist()
            msg.linear.x,msg.angular.z = issued.speed,issued.yaw_rate
            self.publisher.publish(msg)
        else:
            self.tracker.hold(now)
            self.zero()
        for event in self.machine.events[self.event_index:]:
            self.event_stream.write(json.dumps(event)+'\n')
            self.get_logger().info(str(event))
        self.event_index = len(self.machine.events)
        if self.truth is not None and now-self.last_sample >= .1:
            self.last_sample = now
            truth = pose_tuple(self.truth.pose.pose)
            body = rectangle(truth,self.vehicle.rear,self.vehicle.front,self.vehicle.half_width)
            clearance = polygon_clearance(body,self.obstacles)
            direction = self.tracker.legs[self.tracker.index].direction if self.loaded_plan else 0
            self.writer.writerow(dict(time_s=now,phase=self.machine.state.value,reason=command.reason,
                                      odom_x=pose[0],odom_y=pose[1],odom_yaw=pose[2],
                                      x_m=truth[0],y_m=truth[1],yaw_rad=truth[2],measured_speed=speed,
                                      command_speed=issued.speed,yaw_rate=issued.yaw_rate,steering=issued.steering,
                                      direction=direction,leg_index=issued.leg_index,clearance_m=clearance,
                                      contact=int(self.contact_count>0),remaining_m=tracking.remaining_m))
            self.stream.flush()
        if command.action == Action.FINISHED:self.finish('parked','verified_standstill')
        elif self.machine.state.value == 'failed':self.finish('failed',command.reason)
        elif now-self.start_sim > 220:self.finish('failed','demo_timeout')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def stop_requested(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGINT,stop_requested)
    signal.signal(signal.SIGTERM,stop_requested)
    node = TrackingDemo()
    try:
        while rclpy.ok() and node.result is None:rclpy.spin_once(node,timeout_sec=.1)
        end = time.monotonic()+1.
        while rclpy.ok() and time.monotonic() < end:
            node.zero()
            rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:node.finish('interrupted','user_stop')
    except Exception as error:
        node.finish('failed',f'{type(error).__name__}: {error}')
    finally:
        node.zero()
        node.stream.close()
        node.event_stream.close()
        status = 0 if node.result and node.result['status'] == 'parked' else 1
        node.destroy_node()
        rclpy.try_shutdown()
    return status


if __name__ == '__main__':sys.exit(main())
