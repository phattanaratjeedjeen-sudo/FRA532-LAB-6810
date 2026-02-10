#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
import math

r = 0.033 # wheel radius
b = 0.16  # distance between wheels

# process noise covariance
Q = np.diag([0.07, 0.07, math.radians(2), 0.05, 0.05])**2             # x, y, theta, v, w

# measurement noise covariance
R_imu = np.diag([math.radians(1.5), 0.03])**2                         # theta, w
R_odom = np.diag([0.05, 0.05, math.radians(1.5), 0.07, 0.07])**2      # x, y, yaw, v, w
R_slam = np.diag([0.003, 0.003, math.radians(1.0)])**2                  # x, y, yaw


def diffDriveModel(xEst, dt, u):
    wR = u[0,0]   
    wL = u[1,0]  
    x  = xEst[0,0]
    y  = xEst[1,0]
    yawN = xEst[2,0]
    v  = xEst[3,0]
    w  = xEst[4,0]

    xN = x + v * math.cos(yawN) * dt
    yN = y + v * math.sin(yawN) * dt
    yawN = yawN + w * dt
    vN = 0.5 * r * (wR + wL)
    wN = (r / b) * (wR - wL)

    return np.array([[xN], [yN], [yawN], [vN], [wN]])


def jacobian_F(xEst, dt):
    yaw = xEst[2,0]
    v = xEst[3,0]
    F = np.array([[1, 0, -v * math.sin(yaw) * dt, math.cos(yaw) * dt, 0],
                  [0, 1,  v * math.cos(yaw) * dt, math.sin(yaw) * dt, 0],
                  [0, 0, 1, 0, dt],
                  [0, 0, 0, 1, 0],
                  [0, 0, 0, 0, 1]])
    return F


def ekf_predict(xEst, PEst, u, dt):
    F = jacobian_F(xEst, dt)
    xPred = diffDriveModel(xEst, dt, u)
    PPred = F @ PEst @ F.T + Q
    return xPred, PPred


def ekf_update_imu(xPred, PPred, z):
    # measure yaw, w
    H = np.array([[0, 0, 1, 0, 0],
                  [0, 0, 0, 0, 1]])
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_imu
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd


def ekf_update_odom(xPred, PPred, z):
    # measure x, y, yaw, v, w
    H = np.eye(5)
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_odom
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd


def ekf_update_slam(xPred, PPred, z):
    # measure x, y, yaw
    H = np.array([[1, 0, 0, 0, 0],
                  [0, 1, 0, 0, 0],
                  [0, 0, 1, 0, 0]])
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_slam
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd


class SlamOdomNode(Node):
    def __init__(self):
        super().__init__('slam_odom_node')
        self.dt = 1/20 
        self.z_wheel = None             # wheel measurement: wR, wL
        self.z_imu = None               # imu measurement: yaw, w
        self.z_slam = None              # slam measurement: x, y, yaw
        self.z_odom = None              # odom measurement: x, y, yaw, v, w
        self.u = np.zeros((2,1))        # control input: wR, wL
        self.x = np.zeros((5,1))        # states: x, y, yaw, v, w
        self.P = np.eye(5) * 0.0001     # initial covariance
        self.imuAvai = False
        self.slamAvai = False
        self.odomAvai = False
        self.ns = self.get_namespace()
        if self.ns == '/':
            self.ns = None

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.wheel_odom_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.pose_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, '/slam/odom', 10)
        self.get_logger().info("slam_odom: begin")


    def wheel_odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        self.z_odom = np.array([[x], [y], [yaw], [v], [w]])
        self.odomAvai = True


    def pose_callback(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_slam =  np.array([[x], [y], [yaw]]) 
        self.slamAvai = True
        

    def joint_state_callback(self, msg: JointState):
        wL = msg.velocity[0]
        wR = msg.velocity[1]
        self.u = np.array([[wR], [wL]])


    def imu_callback(self, msg: Imu):
        q = msg.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        w = msg.angular_velocity.z
        self.z_imu = np.array([[yaw], [w]])
        self.imuAvai = True
        

    def timer_callback(self):
        self.x, self.P = ekf_predict(self.x, self.P, self.u, self.dt) 
        if self.slamAvai and self.z_slam is not None:
            self.x, self.P = ekf_update_slam(self.x, self.P, self.z_slam)
            self.slamAvai = False
        if self.odomAvai and self.z_odom is not None:
            self.x, self.P = ekf_update_odom(self.x, self.P, self.z_odom) 
            self.odomAvai = False
        if self.imuAvai and self.z_imu is not None:
            self.x, self.P = ekf_update_imu(self.x, self.P, self.z_imu)     
            self.imuAvai = False
        self.pub_odom()


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        # pose
        msg.pose.pose.position.x = self.x[0,0]
        msg.pose.pose.position.y = self.x[1,0]
        q = quaternion_from_euler(0, 0, self.x[2,0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        # twist
        msg.twist.twist.linear.x = self.x[3,0]
        msg.twist.twist.angular.z = self.x[4,0]

        self.odom_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlamOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
