#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from math import sin, cos, atan2
import numpy as np
from tf2_ros import TransformBroadcaster

b = 0.16                                        # distance between wheels
r = 0.033                                       # wheel radius

class WheelPoseNode(Node):
    def __init__(self):
        super().__init__('wheel_pose_node')
        self.dt = 1/20
        self.create_subscription(JointState, 'joint_states', self.joint_state_callback, 10)
        self.create_subscription(Imu, 'imu', self.imu_callback, 10)
        self.create_timer(self.dt, self.timer_callback)
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.path_publisher = self.create_publisher(Path, 'robot_path', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info('wheel odom: begin')
        self.robot_position = np.array([0.0, 0.0, 0.0])
        self.robot_twist = np.array([0.0, 0.0])
        self.wheel_omega = np.array([0.0, 0.0])

        self.prev_time = self.get_clock().now()
        self.yaw = 0.0
        self.yaw_rate = 0.0  # Angular velocity from IMU

    def imu_callback(self, msg: Imu):
        self.yaw_rate = msg.angular_velocity.z
        q = msg.orientation
        quaternion = [q.x, q.y, q.z, q.w]
        (_,_,self.yaw) = euler_from_quaternion(quaternion)

    def joint_state_callback(self, msg: JointState):
        self.wheel_omega[0] = msg.velocity[0]
        self.wheel_omega[1] = msg.velocity[1]

    def forward_kinematics(self, rwheel_velocity, lwheel_velocity):
        fk_constant =  r * np.array([[0.5,  0.5],
                                     [1/b, -1/b]])
        wheel_velocity = np.array([rwheel_velocity, lwheel_velocity])
        robot_twist = np.dot(fk_constant, wheel_velocity)
        robot_twist[0] = 0 if abs(robot_twist[0]) < 0.0001 else robot_twist[0] 
        robot_twist[1] = 0 if abs(robot_twist[1]) < 0.0001 else robot_twist[1] 
        return robot_twist
    
    def get_wheel_speeds(self, wheel_omega: np.ndarray):
        wheel_speeds = r * wheel_omega
        return wheel_speeds

    def publish_odometry(self, linear_vel, angular_vel):
        # self.get_logger().info(f'angular_vel in publish: {angular_vel}')
        current_time = self.get_clock().now().to_msg()

        odom_msg = Odometry()
        odom_msg.header.stamp = current_time
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        # Set position
        odom_msg.pose.pose.position.x = self.robot_position[0]
        odom_msg.pose.pose.position.y = self.robot_position[1]
        odom_msg.pose.pose.position.z = 0.0

        # Set orientation (convert yaw to quaternion)
        quaternion = quaternion_from_euler(0, 0, self.robot_position[2])
        odom_msg.pose.pose.orientation.x = quaternion[0]
        odom_msg.pose.pose.orientation.y = quaternion[1]
        odom_msg.pose.pose.orientation.z = quaternion[2]
        odom_msg.pose.pose.orientation.w = quaternion[3]

        # Set velocities
        odom_msg.twist.twist.linear.x = linear_vel
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = angular_vel

        self.odom_publisher.publish(odom_msg)

        # Publish TF transform (odom -> base_link)
        t = TransformStamped()
        t.header.stamp = current_time
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        # Set translation
        t.transform.translation.x = self.robot_position[0]
        t.transform.translation.y = self.robot_position[1]
        t.transform.translation.z = 0.0

        # Set rotation
        t.transform.rotation.x = quaternion[0]
        t.transform.rotation.y = quaternion[1]
        t.transform.rotation.z = quaternion[2]
        t.transform.rotation.w = quaternion[3]

        self.tf_broadcaster.sendTransform(t)

        # Publish path
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = current_time
        pose_stamped.header.frame_id = 'odom'
        pose_stamped.pose.position.x = self.robot_position[0]
        pose_stamped.pose.position.y = self.robot_position[1]
        pose_stamped.pose.position.z = 0.0
        pose_stamped.pose.orientation.x = quaternion[0]
        pose_stamped.pose.orientation.y = quaternion[1]
        pose_stamped.pose.orientation.z = quaternion[2]
        pose_stamped.pose.orientation.w = quaternion[3]
        
        self.path.poses.append(pose_stamped)
        self.path.header.stamp = current_time
        self.path_publisher.publish(self.path)

    def timer_callback(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.prev_time).nanoseconds * 1e-9

        # Get linear velocity from wheel odometry
        self.robot_twist = self.forward_kinematics(self.wheel_omega[0], self.wheel_omega[1])
        linear_velocity = self.robot_twist[0]  # Forward velocity from wheels
        angular_velocity = self.robot_twist[1] # self.yaw_rate  #
        self.get_logger().info(f'angular_velocity in timer: {angular_velocity}')
        dx = linear_velocity * cos(self.robot_position[2]) * dt
        dy = linear_velocity * sin(self.robot_position[2]) * dt
        dtheta = angular_velocity * dt

        self.robot_position[0] += dx
        self.robot_position[1] += dy
        self.robot_position[2] += dtheta

        # Normalize yaw to [-pi, pi]
        self.robot_position[2] = atan2(sin(self.robot_position[2]), cos(self.robot_position[2]))

        self.publish_odometry(linear_velocity, angular_velocity)

        self.prev_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = WheelPoseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
