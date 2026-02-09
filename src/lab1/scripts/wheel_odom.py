#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import numpy as np
import math


w = 0.16/2                       # half distance between wheels   
rho = 0.066/2                    # wheel radius

def diffDrive(u_current, u_prev, x_prev, dt, rho, w):
    """Calculate differential drive odometry
    Args:
        u_current: current wheel positions [left, right]
        u_prev: previous wheel positions [left, right]
        x_prev: previous state [x, y, yaw, v, yaw_rate]
        dt: time step
        rho: wheel radius
        w: half distance between wheels
    Returns:
        x: new state [x, y, yaw, v, yaw_rate]
    """
    dthetaL = u_current[0,0] - u_prev[0,0]  # left wheel delta
    dthetaR = u_current[1,0] - u_prev[1,0]  # right wheel delta
    
    x = x_prev[0,0] + 0.5*rho*(dthetaL - dthetaR)*math.cos(x_prev[2,0])  # x
    y = x_prev[1,0] + 0.5*rho*(dthetaL - dthetaR)*math.sin(x_prev[2,0])  # y
    yaw = x_prev[2,0] + (0.5*rho/w)*-(dthetaL + dthetaR)                   # yaw
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    
    s = math.sqrt(x**2 + y**2)
    s_prev = math.sqrt(x_prev[0,0]**2 + x_prev[1,0]**2)
    ds = s - s_prev
    v = ds / dt                                                       # v
    w = (yaw - x_prev[2,0]) / dt                                      # yaw_rate
    
    return np.array([ [x], [y], [yaw], [v], [w] ])

class wheelOdomNode(Node):
    def __init__(self):
        super().__init__('wheel_odom_node')
        self.dt = 1/20
        self.first_msg = True
        self.u = np.zeros((2,1))     
        self.u_o = np.array([[0.0], [0.0]])
        self.x = np.array([[0.0], [0.0], [0.0], [0.0], [0.0]])
        self.x_o = np.array([[0.0], [0.0], [0.0], [0.0], [0.0]])
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.get_logger().info("wheel_odom_node: begin")


    def joint_state_callback(self, msg: JointState):
        self.u[0, 0] = msg.position[0]   # left wheel
        self.u[1, 0] = -msg.position[1]  # right wheel
        if self.first_msg:
            self.u_o = self.u.copy()
            self.first_msg = False


    def timer_callback(self):
        self.x = diffDrive(self.u, self.u_o, self.x_o, self.dt, rho, w)
        self.u_o = self.u.copy()
        self.x_o = self.x.copy()
        self.pub_odom()


    def pub_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = '/base_link'
        # Set pose
        msg.pose.pose.position.x = self.x[0, 0]
        msg.pose.pose.position.y = self.x[1, 0]
        q = quaternion_from_euler(0, 0, self.x[2, 0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]

        msg.twist.twist.linear.x = self.x[3, 0]
        msg.twist.twist.angular.z = self.x[4, 0]

        self.odom_publisher.publish(msg)
        self.publish_tf(msg)

    
    def publish_tf(self, odom_msg: Odometry):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = '/base_link'
        t.transform.translation.x = odom_msg.pose.pose.position.x
        t.transform.translation.y = odom_msg.pose.pose.position.y
        t.transform.rotation.x = odom_msg.pose.pose.orientation.x
        t.transform.rotation.y = odom_msg.pose.pose.orientation.y
        t.transform.rotation.z = odom_msg.pose.pose.orientation.z
        t.transform.rotation.w = odom_msg.pose.pose.orientation.w
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = wheelOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
