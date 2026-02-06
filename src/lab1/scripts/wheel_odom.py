#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Pose2D, Twist
from tf_transformations import euler_from_quaternion
import numpy as np
from math import sin, cos, atan2

r = 0.033 # wheel radius
b = 0.16  # distance between wheels

def diffDriveModel(xEst, dt, u):
    wL = u[0]   # left wheel angular velocity
    wR = u[1]   # right wheel angular velocity
    x  = xEst[0]
    y  = xEst[1]
    theta = xEst[2]
    v  = xEst[3]
    w  = xEst[4]

    xN = x + v * cos(theta) * dt
    yN = y + v * sin(theta) * dt
    thetaN = theta + w * dt
    vN = 0.5 * r * (wR + wL)
    wN = (b / r) * (wR - wL)
    return np.array([xN, yN, thetaN, vN, wN])


class wheelOdomNode(Node):
    def __init__(self):
        super().__init__('wheel_odom_node')
        self.dt = 1/20 
        self.z_wheel = np.zeros(2)  # wL, wR
        self.z_imu = np.zeros(2)    # theta, w
        self.x = np.zeros(5)        # x, y, theta, v, w
        self.wheelAvai = False

        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, 'imu', self.imu_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.pose_publisher = self.create_publisher(Pose2D, 'robot_pose', 10)
        self.twist_publisher = self.create_publisher(Twist, 'robot_twist', 10)

        self.get_logger().info("wheel odom: begin")

    def joint_state_callback(self, msg: JointState):
        wL = msg.velocity[0]
        wR = msg.velocity[1]
        self.z_wheel = np.array([wL, wR])
        self.wheelAvai = True

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        (_, _, theta) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        w = msg.angular_velocity.z
        self.z_imu = np.array([theta, w])
        
    def timer_callback(self):
        if self.wheelAvai:
            self.x = diffDriveModel(self.x, self.dt, self.z_wheel)
            self.wheelAvai = False
        self.pub_pose()
        self.pub_twist()

    def pub_twist(self):
        msg = Twist()
        msg.linear.x = self.x[3]
        msg.angular.z = self.x[4]
        self.twist_publisher.publish(msg)

    def pub_pose(self):
        msg = Pose2D()
        msg.x = self.x[0]
        msg.y = self.x[1]
        msg.theta = self.x[2]
        self.pose_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = wheelOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
