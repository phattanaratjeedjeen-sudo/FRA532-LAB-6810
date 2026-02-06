#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Pose2D, Twist
from tf_transformations import euler_from_quaternion
import numpy as np
from math import sin, cos

r = 0.033 # wheel radius
b = 0.16  # distance between wheels

# porcess noise covariance
Q = np.diag([0.001, 0.001, 0.001, 0.001, 0.001]) # x, y, theta, v, w

# measurement noise covariance
R_imu = np.diag([0.01, 0.01])               # theta, w
R_odom = np.diag([0.05, 0.05])              # wl, wr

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

def jacobian_F(xEst, dt):
    theta = xEst[2]
    v = xEst[3]

    F = np.eye(5)
    F[0,2] = -v * sin(theta) * dt
    F[0,3] = cos(theta) * dt
    F[1,2] = v * cos(theta) * dt
    F[1,3] = sin(theta) * dt
    F[2,4] = dt
    return F

def ekf_predict(xEst, PEst, u, dt):
    F = jacobian_F(xEst, dt)
    xPred = diffDriveModel(xEst, dt, u)
    PPred = F @ PEst @ F.T + Q
    return xPred, PPred

def ekf_update_imu(xPred, PPred, z):
    H = np.zeros((2, 5))
    H[0,2] = 1.0   
    H[1,4] = 1.0  
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_imu
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd

def ekf_update_odom(xPred, PPred, z):
    H = np.zeros((2, 5))
    H[0,3] = 1.0  
    H[0,4] = b/2
    H[1,3] = 1.0
    H[1,4] = -b/2
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_odom
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd

class EKFOdomNode(Node):
    def __init__(self):
        super().__init__('ekf_odom_node')
        self.dt = 1/20 
        self.z_wheel = np.zeros(2)  # wL, wR
        self.z_imu = np.zeros(2)    # theta, w
        self.x = np.zeros(5)        # x, y, theta, v, w
        self.P = np.eye(5) * 0.0001
        self.wheelAvai = False
        self.imuAvai = False

        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, 'imu', self.imu_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.pose_publisher = self.create_publisher(Pose2D, 'robot_pose', 10)
        self.twist_publisher = self.create_publisher(Twist, 'robot_twist', 10)

        self.get_logger().info("ekf odom: begin")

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
        self.imuAvai = True
        
    def timer_callback(self):
        self.x, self.P = ekf_predict(self.x, self.P, self.z_wheel, self.dt) # (xEst, PEst, u, dt)
        if self.imuAvai:
            self.x, self.P = ekf_update_imu(self.x, self.P, self.z_imu)     # (xPred, PPred, z)
            self.imuAvai = False
        if self.wheelAvai:
            self.x, self.P = ekf_update_odom(self.x, self.P, self.z_wheel)  # (xPred, PPred, z)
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
    node = EKFOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
