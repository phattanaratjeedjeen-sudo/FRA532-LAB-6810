#!/usr/bin/python3

import angles
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import numpy as np
from scipy.spatial import KDTree
import math

wheel_radius = 0.033
wheel_base = 0.16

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
        
        self.dist_threshold = 0.1      
        self.angle_threshold = math.radians(5.0)        

        qos_profile = QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(LaserScan, '/scan', self.laser_scan_callback, qos_profile)
        self.create_subscription(Odometry, '/ekf/odom', self.ekf_odom_callback, 10)
        self.icp_odom_publisher = self.create_publisher(Odometry, 'odom', 10)

    
    def ekf_odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (_, _, yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        yaw = angles.normalize_angle(yaw)
        self.pose_cur = np.array([[x], [y], [yaw]])

        if self.pose_prev is not None:
            # Calculate linear differences for x and y 
            dx = self.pose_cur[0, 0] - self.pose_prev[0, 0]
            dy = self.pose_cur[1, 0] - self.pose_prev[1, 0]

            # Calculate shortest distance for yaw to handle wrap-around [cite: 1, 2]
            dyaw = angles.shortest_angular_distance(self.pose_prev[2, 0], self.pose_cur[2, 0])
            
            self.dpose = np.array([[dx], [dy], [dyaw]])
        
        self.pose_prev = self.pose_cur.copy()

    def laser_scan_callback(self, msg: LaserScan):
        ranges = np.array(msg.ranges)
        scan_angles = np.arange(msg.angle_min, msg.angle_max + msg.angle_increment, msg.angle_increment)
        valid_mask = (ranges > msg.range_min) & (ranges <= msg.range_max) & (ranges != 0)
        ranges = ranges[valid_mask]
        scan_angles = scan_angles[valid_mask]
        x = ranges * np.cos(scan_angles)
        y = ranges * np.sin(scan_angles)
        point_cur = (np.column_stack((x, y)))

        if self.point_prev is not None:

            dx = self.pose_cur[0,0] - self.last_icp_pose[0,0]
            dy = self.pose_cur[1,0] - self.last_icp_pose[1,0]
            dist_moved = math.sqrt(dx**2 + dy**2)
            
            # Calculate angular difference with normalization
            dtheta = abs(angles.shortest_angular_distance(self.last_icp_pose[2,0], self.pose_cur[2,0]))

            if dist_moved > self.dist_threshold or dtheta > self.angle_threshold:
                self.get_logger().info("Running ICP")
        
                initial_guess = self.dpose
                refined_transform = self.run_icp(self.point_prev, point_cur, initial_guess)
                self.update_odom(refined_transform)
                
                # Update the last ICP pose to current
                self.last_icp_pose = self.pose_cur.copy()
        
        # Always update point_prev for next scan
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

        # 1. Compute Centroids
        mu_src = np.mean(src_matched, axis=0)
        mu_ref = np.mean(ref_matched, axis=0)

        # 2. Center the points
        src_centered = src_matched - mu_src
        ref_centered = ref_matched - mu_ref

        # 3. Compute Covariance Matrix H
        H = src_centered.T @ ref_centered

        # 4. SVD
        U, S, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T

        # Special case for reflection (determinant should be 1)
        if np.linalg.det(R) < 0:
            Vt[1, :] *= -1
            R = Vt.T @ U.T

        # 5. Extract Translation
        t = mu_ref - R @ mu_src
        
        # 6. Extract Yaw from Rotation Matrix
        yaw = np.arctan2(R[1, 0], R[0, 0])
        
        return np.array([[t[0]], [t[1]], [yaw]])
    

    def run_icp(self, ref_points, src_points, initial_guess, max_iterations=30):

        total_transform = initial_guess.copy()
        transformed_points = self.apply_transform(src_points, total_transform)
        
        for i in range(max_iterations):
            indices, distances = self.find_nearest_neighbors(ref_points, transformed_points)
            
            keep = distances < 0.3
            if np.sum(keep) < 5: break # Not enough good matches
            
            matched_src = transformed_points[keep]
            matched_ref = ref_points[indices[keep]]

            # Calculate local refinement
            T_refine = self.calculate_svd(matched_ref, matched_src)
            
            # Update the total transformation and the points
            total_transform += T_refine
            transformed_points = self.apply_transform(transformed_points, T_refine)
            
            # Early exit if refinement is tiny
            if np.linalg.norm(T_refine) < 1e-5:
                break

        self.get_logger().info(f"ICP finished in {i+1} iterations with {np.sum(keep)} matches")
        return total_transform
    
    def update_odom(self, refined_transform):
        # 1. Update the global position based on the previous pose + new transformation
        dx, dy, dyaw = refined_transform.flatten()
        
        # Current global orientation
        current_yaw = self.icp_pose_previous[2, 0]
        
        # Rotate the relative dx, dy into the global frame
        global_dx = dx * np.cos(current_yaw) - dy * np.sin(current_yaw)
        global_dy = dx * np.sin(current_yaw) + dy * np.cos(current_yaw)
        
        # 2. Accumulate
        self.icp_pose[0, 0] = self.icp_pose_previous[0, 0] + global_dx
        self.icp_pose[1, 0] = self.icp_pose_previous[1, 0] + global_dy
        self.icp_pose[2, 0] = angles.normalize_angle(self.icp_pose_previous[2, 0] + dyaw)
        
        # 3. Publish and store for next iteration
        self.pub_icp_odom()
        self.icp_pose_previous = self.icp_pose.copy()


    def pub_icp_odom(self):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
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
