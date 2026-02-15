#!/usr/bin/python3

import angles
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from scipy.spatial import KDTree
from std_msgs.msg import Int32MultiArray
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import numpy as np

import math


class ICPOdomNode(Node):
    def __init__(self):
        super().__init__('ICP_odom_node')
        self.pose_prev = None
        self.point_prev = None
        self.pose_cur = np.zeros((3,1))                     # x, y, yaw
        self.dpose = np.zeros((3,1))                        # dx, dy, dyaw
        self.icp_pose = np.zeros((3,1))
        self.icp_pose_previous = np.zeros((3,1))
        self.last_icp_pose = np.zeros((3,1))                # x, y, yaw
        
        self.dist_threshold = 0.2      
        self.angle_threshold = math.radians(7.5)        

        qos_profile = QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self.laser_scan_callback, qos_profile)
        self.create_subscription(Odometry, '/ekf/odom', self.ekf_odom_callback, 10)
        self.icp_odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.num_matches_publisher = self.create_publisher(Int32MultiArray, 'matches', 10)   

        self.get_logger().info("icp_odom: begin")

    
    def ekf_odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        yaw = angles.normalize_angle(yaw)
        self.pose_cur = np.array([[x], [y], [yaw]])


    def laser_scan_callback(self, msg: LaserScan):
        ranges = np.array(msg.ranges)
        scan_angles = np.arange(msg.angle_min, msg.angle_max + msg.angle_increment, msg.angle_increment)
        valid_mask = (ranges > msg.range_min) & (ranges <= msg.range_max) & (ranges != 0)
        ranges = ranges[valid_mask]
        scan_angles = scan_angles[valid_mask]
        x = ranges * np.cos(scan_angles)
        y = ranges * np.sin(scan_angles)
        point_cur = (np.column_stack((x, y)))

        if self.point_prev is None:
            self.point_prev = point_cur
            self.last_icp_pose = self.pose_cur.copy()
            return 

        dx = self.pose_cur[0,0] - self.last_icp_pose[0,0]
        dy = self.pose_cur[1,0] - self.last_icp_pose[1,0]
        dist_moved = math.sqrt(dx**2 + dy**2)
        dyaw = angles.shortest_angular_distance(self.last_icp_pose[2,0], self.pose_cur[2,0])
        dtheta = abs(dyaw) 

        # Only run ICP if the robot moved significantly
        if dist_moved > self.dist_threshold or dtheta > self.angle_threshold:     
            initial_guess = np.array([[dx], [dy], [dyaw]]) 
            refined_transform = self.run_icp(self.point_prev, point_cur, initial_guess)
            self.update_odom(refined_transform)
            self.last_icp_pose = self.pose_cur.copy()
            self.point_prev = point_cur


    def apply_transform(self, points, transform):
        dx, dy, yaw = transform.flatten()
        rot = np.array([[np.cos(yaw), -np.sin(yaw)],
                        [np.sin(yaw),  np.cos(yaw)]])
        return (points @ rot.T) + np.array([dx, dy])


    def find_nearest_neighbors(self, ref_points, src_points):
        tree = KDTree(ref_points)
        distances, indices = tree.query(src_points)
        return indices, distances


    def calculate_svd(self, ref_matched, src_matched):
        if len(src_matched) < 3:
            return np.zeros((3, 1))

        # Compute Centroids
        mu_src = np.mean(src_matched, axis=0)
        mu_ref = np.mean(ref_matched, axis=0)

        # Center the points
        src_centered = src_matched - mu_src
        ref_centered = ref_matched - mu_ref
        # Compute Covariance Matrix H
        H = src_centered.T @ ref_centered

        # SVD
        U, S, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T

        # Special case for reflection (determinant should be 1)
        if np.linalg.det(R) < 0:
            Vt[1, :] *= -1
            R = Vt.T @ U.T

        # Extract Translation
        t = mu_ref - R @ mu_src
        
        # Extract Yaw from Rotation Matrix
        yaw = np.arctan2(R[1, 0], R[0, 0])
        
        return np.array([[t[0]], [t[1]], [yaw]])
    

    def run_icp(self, ref_points, src_points, initial_guess, max_iterations=50):
        total_transform = initial_guess.copy()
        transformed_points = self.apply_transform(src_points, total_transform)
        for i in range(max_iterations):
            indices, distances = self.find_nearest_neighbors(ref_points, transformed_points)
            
            keep = distances < 0.3
            if np.sum(keep) < 10: 
                break
            
            matched_src = transformed_points[keep]
            matched_ref = ref_points[indices[keep]]
            T_refine = self.calculate_svd(matched_ref, matched_src)
            total_transform += T_refine
            transformed_points = self.apply_transform(transformed_points, T_refine)
            
            if np.linalg.norm(T_refine) < 1e-5:
                break

        # self.get_logger().info(f"ICP finished in {i+1} iterations with {np.sum(keep)} matches")
        msg = Int32MultiArray()
        msg.data = [i+1, int(np.sum(keep))]
        self.num_matches_publisher.publish(msg)

        return total_transform
    

    def update_odom(self, refined_transform):

        dx, dy, dyaw = refined_transform.flatten()
        current_yaw = self.icp_pose_previous[2, 0]
        
        global_dx = dx * np.cos(current_yaw) - dy * np.sin(current_yaw)
        global_dy = dx * np.sin(current_yaw) + dy * np.cos(current_yaw)
        
        self.icp_pose[0, 0] = self.icp_pose_previous[0, 0] + global_dx
        self.icp_pose[1, 0] = self.icp_pose_previous[1, 0] + global_dy
        self.icp_pose[2, 0] = angles.normalize_angle(self.icp_pose_previous[2, 0] + dyaw)
        
        self.pub_icp_odom()
        self.icp_pose_previous = self.icp_pose.copy()


    def pub_icp_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'icp/odom'
        msg.child_frame_id = 'icp/base_link'
        msg.pose.pose.position.x = self.icp_pose[0,0]
        msg.pose.pose.position.y = self.icp_pose[1,0]
        q = quaternion_from_euler(0, 0, self.icp_pose[2,0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        self.icp_odom_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ICPOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__=='__main__':
    main()
