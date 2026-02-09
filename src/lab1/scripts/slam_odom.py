#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
import numpy as np
import math

r = 0.033 # wheel radius
b = 0.16  # distance between wheels

# process noise covariance
Q = np.diag([0.005, 0.005, math.radians(1), 0.005, 0.005])**2 # x, y, theta, v, w

# measurement noise covariance
R_imu = np.diag([math.radians(1), 0.01])**2        # theta, w
R_odom = np.diag([0.01, 0.01])**2                 # wR, wL
R_slam = np.diag([0.01, 0.01])**2                 # x, y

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


def ekf_update_wheel(xPred, PPred, z):
    # measure x, y
    H = np.array([[0, 0, 0, 1, b/2],
                  [0, 0, 0, 1,-b/2]]) / r
    zN = H @ xPred
    y = z - zN
    S = H @ PPred @ H.T + R_odom
    K = PPred @ H.T @ np.linalg.inv(S)
    xUpd = xPred + K @ y
    PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
    return xUpd, PUpd


def ekf_update_slam(xPred, PPred, z):
    # measure x, y
    H = np.array([[1, 0, 0, 0, 0],
                  [0, 1, 0, 0, 0]])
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
        self.u = np.zeros((2,1))        # control input: wR, wL
        self.x = np.zeros((5,1))        # states: x, y, yaw, v, w
        self.P = np.eye(5) * 0.0001     # initial covariance
        self.wheelAvai = False
        self.imuAvai = False
        self.slamAvai = False
        self.ns = self.get_namespace()
        if self.ns == '/':
            self.ns = None

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.pose_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_transforms()
        self.get_logger().info("slam_odom: begin")


    def pose_callback(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        # q = msg.pose.pose.orientation
        # (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.z_slam =  np.array([[x], [y]]) 
        self.slamAvai = True
        

    def joint_state_callback(self, msg: JointState):
        wL = msg.velocity[0]
        wR = msg.velocity[1]
        self.z_wheel = np.array([[wR], [wL]])
        self.u = np.array([[wR], [wL]])
        self.wheelAvai = True


    def imu_callback(self, msg: Imu):
        q = msg.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        w = msg.angular_velocity.z
        self.z_imu = np.array([[yaw], [w]])
        self.imuAvai = True
        

    def timer_callback(self):
        self.x, self.P = ekf_predict(self.x, self.P, self.u, self.dt) 
        if self.imuAvai and self.z_imu is not None:
            self.x, self.P = ekf_update_imu(self.x, self.P, self.z_imu)     
            self.imuAvai = False
        if self.wheelAvai and self.z_wheel is not None:
            self.x, self.P = ekf_update_wheel(self.x, self.P, self.z_wheel) 
            self.wheelAvai = False
        if self.slamAvai and self.z_slam is not None:
            self.x, self.P = ekf_update_slam(self.x, self.P, self.z_slam)
            self.slamAvai = False
        self.pub_odom()


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = f'{self.ns}/base_link' if self.ns else 'base_link'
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
        self.publish_tf(msg)


    def publish_tf(self, odom_msg: Odometry):
        t = TransformStamped()
        t.header.stamp = odom_msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = odom_msg.child_frame_id
        t.transform.translation.x = odom_msg.pose.pose.position.x
        t.transform.translation.y = odom_msg.pose.pose.position.y
        t.transform.rotation.x = odom_msg.pose.pose.orientation.x
        t.transform.rotation.y = odom_msg.pose.pose.orientation.y
        t.transform.rotation.z = odom_msg.pose.pose.orientation.z
        t.transform.rotation.w = odom_msg.pose.pose.orientation.w
        self.tf_broadcaster.sendTransform(t)


    def publish_static_transforms(self):
        t = TransformStamped()
        t.header.stamp.sec = 0
        t.header.stamp.nanosec = 0
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'base_scan'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.15
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = SlamOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
