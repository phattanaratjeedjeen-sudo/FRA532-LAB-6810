#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler, euler_from_quaternion
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import numpy as np
import math

r = 0.066/2 # wheel radius
b = 0.16/2    # distance between wheels

def diffDriveModel(xEst, xPrev, dt, u, uPrev):
    # wL = u[0, 0]  
    # wR = u[1, 0]

    thetaL = u[0, 0]     
    thetaR = u[1, 0]

    # x  = xEst[0, 0]     
    # y  = xEst[1, 0] 
    # yaw = xEst[2, 0]
    # v  = xEst[3, 0]
    # w  = xEst[4, 0]  

    # xN = x + v * math.cos(yaw) * dt
    # yN = y + v * math.sin(yaw) * dt
    # yawN = yaw + w * dt
    # vN = 0.5 * r * (wR + wL)
    # wN = (r / b) * (wR - wL) 
    
    dthetaL = thetaL - uPrev[0, 0]
    dthetaR = thetaR - uPrev[1, 0]
    x = xPrev[0, 0] + r * 0.5 * (dthetaL - dthetaR) * math.cos(xPrev[2, 0])
    y = xPrev[1, 0] + r * 0.5 * (dthetaL - dthetaR) * math.sin(xPrev[2, 0])
    yaw = xPrev[2, 0] + (r *0.5 / b) * (thetaL - thetaR)
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))  # normalize angle
    
    s = math.sqrt(x**2 + y**2)
    sPrev = math.sqrt(xPrev[0, 0]**2 + xPrev[1, 0]**2)
    v = (s - sPrev) / dt
    w = (yaw - xPrev[2, 0]) / dt
    
    # return np.array([[xN], [yN], [yawN], [vN], [wN]])
    return np.array([[x], [y], [yaw], [v], [w]])

class WheelOdomNode(Node):
    def __init__(self):
        super().__init__('wheel_odom_node')
        self.dt = 1/20
        self.u = np.zeros((2,1))        # control input: wL, wR
        self.z_wheel = np.zeros((2,1))  # measured wL, wR
        self.x = np.zeros((5,1))        # states: x, y, yaw, v, w
        self.u_prev = np.zeros((2,1))
        self.x_prev = np.zeros((5,1))
        self.ns = self.get_namespace()
        if self.ns == '/':
            self.ns = None

        self.first_call = True
        self.offset = np.zeros((2,1))
        self.last_time = self.get_clock().now()
        
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info("wheel_odom: begin")

    def imu_callback(self, msg: Imu):
        q = msg.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        # self.x[2, 0] = yaw


    # def joint_state_callback(self, msg: JointState):
    #     wL = msg.velocity[0]
    #     wR = msg.velocity[1]
    #     self.z_wheel = np.array([[wL], [wR]])
    #     self.u = self.z_wheel


    def joint_state_callback(self, msg: JointState):
        thetaL = msg.position[0]
        thetaR = - msg.position[1]
        self.z_wheel = np.array([[thetaL], [thetaR]])
        self.u = self.z_wheel
        # self.u = self.z_wheel

        if self.first_call:
            self.u_o = self.u.copy()
            self.first_call = False


    def timer_callback(self):
        # current_time = self.get_clock().now()
        # dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
        # dt = self.dt if dt <= 0 else dt

        self.x = diffDriveModel(self.x, self.x_prev, self.dt, self.u, self.u_prev)

        self.x_prev = self.x.copy()
        self.u_prev = self.u.copy()
        # self.last_time = current_time

        self.pub_odom()


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = f'{self.ns}/base_link' if self.ns else 'base_link'
        # pose
        msg.pose.pose.position.x = self.x[0, 0]
        msg.pose.pose.position.y = self.x[1, 0]
        q = quaternion_from_euler(0, 0, self.x[2, 0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        # twist
        msg.twist.twist.linear.x = self.x[3, 0]
        msg.twist.twist.angular.z = self.x[4, 0]

        self.odom_publisher.publish(msg)
        self.publish_tf(msg)


    def publish_tf(self, odom_msg: Odometry):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = odom_msg.child_frame_id
        t.transform.translation.x = odom_msg.pose.pose.position.x
        t.transform.translation.y = odom_msg.pose.pose.position.y
        t.transform.rotation.x = odom_msg.pose.pose.orientation.x
        t.transform.rotation.y = odom_msg.pose.pose.orientation.y
        t.transform.rotation.z = odom_msg.pose.pose.orientation.z
        t.transform.rotation.w = odom_msg.pose.pose.orientation.w
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
