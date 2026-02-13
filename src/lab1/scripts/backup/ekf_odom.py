#!/usr/bin/python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from lab1.ekf import EKF
import numpy as np

wheel_radius = 0.033
wheel_base = 0.16


class EKFOdomNode(Node):
    def __init__(self):
        super().__init__('ekf_odom_node')
        # process noise covariance
        self.Q = np.diag([0.07, 0.07, math.radians(3)])**2             # x, y, yaw

        # measurement noise covariance
        self.R_imu  = np.diag([math.radians(1.5)])**2                  # yaw
        self.R_odom = np.diag([0.05, 0.05, math.radians(2.5)])**2      # x, y, yaw       
        
        self.dt = 1/50 
        self.x = np.zeros((3,1))          # states: x, y, yaw
        self.u = np.zeros((2,1))          # control inputs: v, w
        self.P = np.eye(3) * 0.0001       # initial covariance

        self.z_odom = np.zeros((3,1))     # measurement from wheel odom
        self.z_imu = np.zeros((1,1))      # measurement from imu

        self.odom_avai = False
        self.imu_avai = False

        self.k = 30                       # wheel vel compensate constant

        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.wheel_odom_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.get_logger().info("ekf_odom: begin")


    def wheel_odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_odom = np.array([[x], [y], [yaw]])
        self.odom_avai = True
    
    
    def joint_state_callback(self, msg: JointState):
        wL = self.k * msg.velocity[0]   # left wheel vel
        wR = self.k * msg.velocity[1]   # right wheel vel
        v = 0.5 * wheel_radius * (wL + wR)
        w = wheel_radius * (wR - wL) / wheel_base
        self.u = np.array([[v], [w]])


    def imu_callback(self, msg: Imu):
        q = msg.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_imu = np.array([[yaw]])
        self.imu_avai = True


    def timer_callback(self):
        self.x, self.P = EKF().ekf_predict(self.x, self.P, self.u, self.dt, self.Q)
        if self.odom_avai:
            self.x, self.P = EKF().ekf_odom_update(self.x, self.P, self.z_odom, self.R_odom)
            self.odom_avai = False
        if self.imu_avai:
            self.x, self.P = EKF().ekf_imu_update(self.x, self.P, self.z_imu, self.R_imu)
            self.imu_avai = False
            
        self.pub_odom()


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x[0,0]
        msg.pose.pose.position.y = self.x[1,0]
        q = quaternion_from_euler(0, 0, self.x[2,0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        self.odom_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EKFOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
