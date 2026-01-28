#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose2D
from math import sin, cos

class WheelPoseNode(Node):
    def __init__(self):
        super().__init__('wheel_pose_node')
        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)
        self.create_timer(1/20, self.timer_callback)
        self.pose_publisher = self.create_publisher(Pose2D, 'robot_pose', 10)
        self.get_logger().info('wheel pose begin')

        self.w1 = 0.0 # Right wheel position
        self.w2 = 0.0 # Left wheel position
        self.yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.rho = 0.066/2  # Wheel radius
        self.w = 0.16/2     # Distance from center to wheel

        self.w1_old = 0.0
        self.w2_old = 0.0
        self.x_old = 0.0
        self.y_old = 0.0
        self.yaw_old = 0.0
        self.first_msg = True

    def joint_state_callback(self, msg: JointState):
        self.w1 = msg.position[1]
        self.w2 = -msg.position[0]
        
        if self.first_msg: # Initialize values
            self.w1_old = self.w1
            self.w2_old = self.w2
            self.first_msg = False
        
    def timer_callback(self):
        self.wheel_odometry_compute()
        self.publish_pose()
        # self.get_logger().info(f'w1: x={self.w1:.2f}, w2={self.w2:.2f}, yaw={self.yaw:.2f}')
        
    def publish_pose(self):
        msg = Pose2D()
        msg.x = self.x
        msg.y = self.y
        msg.theta = self.yaw
        self.pose_publisher.publish(msg)

    def wheel_odometry_compute(self):
        delta1 = self.w1 - self.w1_old
        delta2 = self.w2 - self.w2_old
        self.x = self.x_old + self.rho/2 * (delta1 - delta2) * cos(self.yaw_old)
        self.y = self.y_old + self.rho/2 * (delta1 - delta2) * sin(self.yaw_old)
        self.yaw = self.yaw_old + self.rho/2 * -(delta1 + delta2)/(self.w)

        # update values
        self.x_old = self.x
        self.y_old = self.y
        self.yaw_old = self.yaw
        self.w1_old = self.w1
        self.w2_old = self.w2

def main(args=None):
    rclpy.init(args=args)
    node = WheelPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
