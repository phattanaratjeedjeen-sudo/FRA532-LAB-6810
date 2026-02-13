#!/usr/bin/python3
import numpy as np
import math


class EKF():
    def __init__(self):
        super().__init__() 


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
        S = H @ PPred @ H.T + R_imu
        K = PPred @ H.T @ np.linalg.inv(S)
        xUpd = xPred + K @ y
        PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
        return xUpd, PUpd


    def ekf_slam_update(self, xPred, PPred, z, R_slam):
        # measure x, y, yaw
        H = np.eye(3)
        zN = H @ xPred
        y = z - zN
        S = H @ PPred @ H.T + R_slam
        K = PPred @ H.T @ np.linalg.inv(S)
        xUpd = xPred + K @ y
        PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
        return xUpd, PUpd
    

    def ekf_icp_update(self, xPred, PPred, z, R_icp):
        # measure x, y, yaw   
        H = np.array([[1, 0, 0],
                      [0, 1, 0],
                      [0, 0, 1]])
        zN = H @ xPred
        y = z - zN
        S = H @ PPred @ H.T + R_icp
        K = PPred @ H.T @ np.linalg.inv(S)
        xUpd = xPred + K @ y
        PUpd = (np.eye(len(xPred)) - K @ H) @ PPred
        return xUpd, PUpd
        