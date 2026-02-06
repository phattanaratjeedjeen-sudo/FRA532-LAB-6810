#!/usr/bin/python3

# from lab1.dummy_module import dummy_function, dummy_var
# import rclpy
# from rclpy.node import Node
import numpy as np


# class DummyNode(Node):
#     def __init__(self):
#         super().__init__('dummy_node')

# def main(args=None):
#     rclpy.init(args=args)
#     node = DummyNode()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__=='__main__':
#     main()


Q = np.diag([
    0.05, 0.05, 0.05,            # position noise
    np.deg2rad(1.0), np.deg2rad(1.0), np.deg2rad(1.0),  # orientation noise (rad)
    0.1, 0.1, 0.1,               # linear velocity noise
    np.deg2rad(0.5), np.deg2rad(0.5), np.deg2rad(0.5),  # angular velocity noise (rad/s)
    0.2, 0.2, 0.2                # linear acceleration noise
]) ** 2

R_odom = np.diag([0.2, 0.2, 0.2, 0.1, 0.1, 0.1]) ** 2

R_imu = np.diag([
    np.deg2rad(1.0), np.deg2rad(1.0), np.deg2rad(1.0),
    np.deg2rad(0.5), np.deg2rad(0.5), np.deg2rad(0.5),
    0.2, 0.2, 0.2
]) ** 2


H = np.zeros((6, 15))
H[3:6, 6:9] = np.eye(3)
x_new = np.zeros((15,1))


I3 = np.eye(3)
print(H)
# print(x_new)
# print(R_odom)
# print(R_imu)