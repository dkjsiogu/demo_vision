#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.qos import QoSProfile
import math


class DemoTraj(Node):
    def __init__(self):
        super().__init__('pfa_demo_trajectory')
        qos = QoSProfile(depth=10)
        self.pub = self.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', qos)
        self.timer = self.create_timer(1.0, self.tick)
        self.t = 0.0
        self.get_logger().info('Publishing demo trajectories to joint_trajectory_controller')

    def tick(self):
        self.t += 1.0
        msg = JointTrajectory()
        msg.joint_names = ['yaw_joint', 'pitch_joint']
        p = JointTrajectoryPoint()
        yaw = math.sin(self.t * 0.3)
        pitch = 0.3 * math.sin(self.t * 0.5)
        p.positions = [yaw, pitch]
        p.time_from_start = rclpy.duration.Duration(seconds=1).to_msg()
        msg.points = [p]
        self.pub.publish(msg)
0

def main():
    rclpy.init()
    node = DemoTraj()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
