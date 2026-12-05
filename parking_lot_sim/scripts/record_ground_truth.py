"""Record Gazebo world rear-axle poses independently of the control node."""
import json
from pathlib import Path

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from ground_truth_io import GroundTruthWriter, pose_record
from parking_ros import spin_until_stopped


class GroundTruthRecorder(Node):
    def __init__(self):
        super().__init__('ground_truth_recorder',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.declare_parameter('output_file','')
        output = self.get_parameter('output_file').value
        if not output:raise ValueError('Set output_file to a new ground_truth.csv path')
        self.writer = GroundTruthWriter(output)
        self.last_stamp = -float('inf')
        self.last_received = -float('inf')
        self.clock_reset_detected = False
        self.rejected = 0
        self.create_subscription(Odometry,'/parking/evaluation_pose',self.on_pose,qos_profile_sensor_data)
        self.get_logger().info(f'Independent ground truth: {self.writer.path}')

    def on_pose(self,msg):
        received = self.get_clock().now().nanoseconds*1e-9
        if received < self.last_received and not self.clock_reset_detected:
            self.clock_reset_detected = True
            self.get_logger().error('Simulation clock reset: recording invalidated; restart in a new file')
            self.save_metadata()
        self.last_received = received
        if self.clock_reset_detected:
            self.rejected += 1
            return
        try:
            p,q = msg.pose.pose.position,msg.pose.pose.orientation
            row = pose_record(msg.header.stamp.sec,msg.header.stamp.nanosec,
                              received,
                              msg.header.frame_id,msg.child_frame_id,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
            if (row['frame_id'] != 'world' or row['child_frame_id'] != 'truth_rear_axle'
                    or row['stamp_s'] <= self.last_stamp):
                raise ValueError('Expected increasing world-frame source poses')
        except ValueError:
            self.rejected += 1
            return
        self.writer.write(row)
        self.last_stamp = row['stamp_s']

    def save_metadata(self):
        metadata = self.writer.path.with_suffix('.metadata.json')
        temporary = metadata.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(dict(
            topic='/parking/evaluation_pose',frame='world',reference='truth_rear_axle',
            samples=self.writer.count,rejected=self.rejected,
            clock_reset_detected=self.clock_reset_detected,
            alignment='source stamp, causal zero-order hold; exact stamps for legacy comparisons'),indent=2)+'\n',encoding='utf-8')
        temporary.replace(metadata)

    def close(self):
        self.writer.close()
        self.save_metadata()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GroundTruthRecorder()
    try:spin_until_stopped(node)
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':main()
