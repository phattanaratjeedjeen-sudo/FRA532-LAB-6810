#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Pose2D
from tf_transformations import euler_from_quaternion
from math import sin, cos
import numpy as np

x = np.array([0.0, 0.0, 0.0])    # x, y, theta
u = np.array([0.0, 0.0])         # angle_left, angle_right
w = 0.16/2                       # half distance between wheels   
rho = 0.066/2                    # wheel radius

class WheelPoseNode(Node):
    def __init__(self):
        super().__init__('wheel_pose_node')
        self.dt = 1/20
        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, 'imu', self.imu_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.pose_publisher = self.create_publisher(Pose2D, 'robot_pose', 10)
        self.get_logger().info('wheel pose: begin')

        self.first_msg = True
        self.u_o = np.array([0.0, 0.0])
        self.x_o = np.array([0.0, 0.0, 0.0])

    def joint_state_callback(self, msg: JointState):
        u[0] = msg.position[0]
        u[1] = -msg.position[1]
        if self.first_msg:
            self.u_o = u.copy()
            self.first_msg = False

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        quaternion = [q.x, q.y, q.z, q.w]
        (_,_,yaw) = euler_from_quaternion(quaternion)
        self.get_logger().info(f'IMU yaw: {yaw:.4f}, {x[2]:.4f}')
        
    def timer_callback(self):
        delta1 = (u[0] - self.u_o[0])
        delta2 = (u[1] - self.u_o[1])
        x[0] = self.x_o[0] + 0.5*rho*(delta2 - delta1)*cos(self.x_o[2])
        x[1] = self.x_o[1] + 0.5*rho*(delta2 - delta1)*sin(self.x_o[2])
        x[2] = self.x_o[2] + (0.5*rho/w)*(-delta2 - delta1)

        self.u_o = u.copy()
        self.x_o = x.copy()

        msg = Pose2D()
        msg.x = x[0]
        msg.y = x[1]
        msg.theta = x[2]
        self.pose_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WheelPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
