#!/usr/bin/python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import numpy as np

wheel_radius = 0.033
wheel_base = 0.16

class EKFOdomNode(Node):
    def __init__(self):
        super().__init__('ekf_odom_node')
        # process noise covariance
        self.Q = np.diag([0.01, 0.01, math.radians(1)])**2             # x, y, yaw

        # measurement noise covariance
        self.R_imu  = np.diag([math.radians(5.0)])**2                  # yaw
        self.R_odom = np.diag([0.1, 0.1, math.radians(10.0)])**2      # x, y, yaw       
        
        self.dt = 1/20
        self.x = np.zeros((3,1))          # states: x, y, yaw
        self.u = np.zeros((2,1))          # control inputs: v, w
        self.P = np.eye(3) * 0.0001       # initial covariance

        self.z_odom = None                # measurement from wheel odom
        self.z_imu = None                 # measurement from imu

        self.odom_avai = False
        self.imu_avai = False     

        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_subscription(Odometry, '/wheel/odom', self.wheel_odom_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.get_logger().info("ekf_odom: begin")

    
    def diffDriveModel(self, x, u, dt):
        B = np.array([[math.cos(x[2,0]) * dt, 0],
                        [math.sin(x[2,0]) * dt, 0],
                        [0, dt]])
        dx = B @ u
        return x + dx


    def jacobian_F(self, x, u, dt):
        v = u[0,0]
        yaw = x[2,0]
        F = np.array([[1, 0, -v * math.sin(yaw) * dt],
                        [0, 1,  v * math.cos(yaw) * dt],
                        [0, 0,  1]])
        return F


    def ekf_predict(self, xEst, PEst, u, dt, Q):
        F = self.jacobian_F(xEst, u, dt)
        xPred = self.diffDriveModel(xEst, u, dt)
        PPred = F @ PEst @ F.T + Q
        return xPred, PPred


    def ekf_odom_update(self, xPred, PPred, z, R_odom):
        # measure x, y, yaw
        H = np.eye(3)
        zN = H @ xPred
        y = z - zN
        y[2,0] = math.atan2(math.sin(y[2,0]), math.cos(y[2,0])) 
        S = H @ PPred @ H.T + R_odom
        K = PPred @ H.T @ np.linalg.inv(S)
        xUpd = xPred + K @ y
        PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
        return xUpd, PUpd


    def ekf_imu_update(self, xPred, PPred, z, R_imu):
        # measure yaw
        H = np.array([[0, 0, 1]])
        zN = H @ xPred
        y = z - zN
        y[0,0] = math.atan2(math.sin(y[0,0]), math.cos(y[0,0]))
        S = H @ PPred @ H.T + R_imu
        K = PPred @ H.T @ np.linalg.inv(S)
        xUpd = xPred + K @ y
        PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
        return xUpd, PUpd


    def wheel_odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_odom = np.array([[x], [y], [yaw]])
        self.odom_avai = True
    
    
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
        self.thetaL_prev = thetaL
        self.thetaR_prev = thetaR


    def imu_callback(self, msg: Imu):
        q = msg.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_imu = np.array([[yaw]])
        self.imu_avai = True


    def timer_callback(self):
        self.x, self.P = self.ekf_predict(self.x, self.P, self.u, self.dt, self.Q)
        if self.odom_avai and self.z_odom is not None:
            self.x, self.P = self.ekf_odom_update(self.x, self.P, self.z_odom, self.R_odom)
            self.odom_avai = False
        if self.imu_avai and self.z_imu is not None:
            self.x, self.P = self.ekf_imu_update(self.x, self.P, self.z_imu, self.R_imu)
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
