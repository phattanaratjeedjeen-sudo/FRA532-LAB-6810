#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler
import numpy as np
import math

wheel_radius = 0.033
wheel_base = 0.16

class wheelOdomNode(Node):
    def __init__(self):
        super().__init__('wheel_odom_node')
        self.x = np.zeros((3,1))  # states: x, y, yaw
        self.u = np.zeros((2,1))  # control inputs: v, w
        self.dt = 1/20

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)


    def joint_state_callback(self, msg: JointState):
        thetaL = msg.position[0]   # left wheel angle
        thetaR = msg.position[1]   # right wheel angle  

        if not hasattr(self, 'thetaL_prev'):
            self.thetaL_prev = thetaL
            self.thetaR_prev = thetaR
            return 
        
        wL = (thetaL - self.thetaL_prev) / self.dt   # left wheel vel
        wR = (thetaR - self.thetaR_prev) / self.dt   # right wheel vel
        v = 0.5 * wheel_radius * (wL + wR)
        w = wheel_radius * (wR - wL) / wheel_base

        self.u = np.array([[v], [w]])
        self.x = self.cal_odometry(self.x, self.u, self.dt)
        self.thetaL_prev = thetaL
        self.thetaR_prev = thetaR
        self.pub_odom()
    
    
    def cal_odometry(self, x, u, dt):
        """
        u = [v, w]^T
        x = [x, y, yaw]^T

        v = 0.5*wheel_radius*(wL + wR)
        w = wheel_radius * (wR - wL) / wheel_base

        dx = v * cos(yaw) * dt
        dy = v * sin(yaw) * dt
        dyaw = w * dt

        xEst = x + dx
        yEst = y + dy
        yawEst = yaw + dyaw

        dx = B @ u 
        B = [[cos(yaw)*dt, 0],
             [sin(yaw)*dt, 0],
             [0, dt]]
        """
        B = np.array([[math.cos(x[2,0]) * dt, 0],
                      [math.sin(x[2,0]) * dt, 0],
                      [0, dt]])
        dx = B @ u
        x = x + dx
        x[2,0] = math.atan2(math.sin(x[2,0]), math.cos(x[2,0])) 
        return x


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x[0, 0]
        msg.pose.pose.position.y = self.x[1, 0]
        q = quaternion_from_euler(0, 0, self.x[2, 0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        self.odom_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = wheelOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
