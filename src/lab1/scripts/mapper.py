#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
import numpy as np
from tf_transformations import euler_from_quaternion


class ICPMapper(Node):
    def __init__(self):
        super().__init__('icp_mapper_node')

        self.map_resolution = 0.05
        self.max_laser_range = 3.5
        self.min_laser_range = 0.1

        # Hit/Miss storage for the Occupancy Grid
        self.hit_count = {}
        self.miss_count = {}

        self.robot_pose = np.zeros((3, 1)) # x, y, yaw
        
        qos_profile = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10) 
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', 10)
        self.map_timer = self.create_timer(5.0, self.publish_map)

        self.get_logger().info("icp_mapper: begin")

    def odom_callback(self, msg: Odometry):
        self.robot_pose[0, 0] = msg.pose.pose.position.x
        self.robot_pose[1, 0] = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.robot_pose[2, 0] = yaw

    def world_to_map(self, x, y):
        """Convert world coordinates (meters) to grid indices."""
        return int(np.floor(x / self.map_resolution)), int(np.floor(y / self.map_resolution))

    def scan_callback(self, msg: LaserScan):
        robot_x, robot_y, robot_yaw = self.robot_pose.flatten()
        robot_mx, robot_my = self.world_to_map(robot_x, robot_y)
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        # Filter valid laser points
        valid = np.isfinite(ranges) & (ranges > self.min_laser_range) & (ranges < self.max_laser_range)
        ranges = ranges[valid]
        angles = angles[valid]

        for r, angle in zip(ranges, angles):
            # Project to global frame based on ICP yaw
            global_angle = robot_yaw + angle
            hit_x = robot_x + r * np.cos(global_angle)
            hit_y = robot_y + r * np.sin(global_angle)

            hit_mx, hit_my = self.world_to_map(hit_x, hit_y)
            self.hit_count[(hit_mx, hit_my)] = self.hit_count.get((hit_mx, hit_my), 0) + 1

            # Use Bresenham to find empty space cells
            # This fills in the 'free' space in your map
            ray_cells = self.bresenham(robot_mx, robot_my, hit_mx, hit_my)
            for cx, cy in ray_cells[:-1]:
                self.miss_count[(cx, cy)] = self.miss_count.get((cx, cy), 0) + 1

    def bresenham(self, x0, y0, x1, y1):
        """Standard line tracing algorithm for grid maps."""
        cells = []
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
        err = dx - dy
        x, y = x0, y0
        while True:
            cells.append((x, y))
            if x == x1 and y == y1: 
                break
            e2 = 2 * err
            if e2 > -dy: 
                err -= dy; x += sx
            if e2 < dx: 
                err += dx; y += sy
        return cells

    def publish_map(self):
        if not self.hit_count: 
            return

        all_cells = list(set(self.hit_count.keys()).union(self.miss_count.keys()))
        min_mx = min(c[0] for c in all_cells)
        max_mx = max(c[0] for c in all_cells)
        min_my = min(c[1] for c in all_cells)
        max_my = max(c[1] for c in all_cells)

        width = max_mx - min_mx + 1
        height = max_my - min_my + 1

        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'icp/odom'
        grid.info.resolution = self.map_resolution
        grid.info.width, grid.info.height = width, height
        grid.info.origin.position.x = min_mx * self.map_resolution
        grid.info.origin.position.y = min_my * self.map_resolution
        
        data = np.full((height, width), -1, dtype=np.int8)
        for (mx, my) in all_cells:
            hits = self.hit_count.get((mx, my), 0)
            misses = self.miss_count.get((mx, my), 0)
            if (hits + misses) > 0:
                ratio = hits / (hits + misses)
                if ratio > 0.6: 
                    data[my - min_my, mx - min_mx] = 100 # Occupied
                elif ratio < 0.4: 
                    data[my - min_my, mx - min_mx] = 0   # Free

        grid.data = data.flatten().tolist()
        self.map_pub.publish(grid)

def main(args=None):
    rclpy.init(args=args)
    node = ICPMapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()