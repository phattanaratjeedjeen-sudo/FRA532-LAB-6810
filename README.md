# LAB1 Kalman Filter / SLAM
# 68340700410 Phattanarat
Assignment: https://github.com/tanakon-apit/FRA532_LAB

## Contents
- [Wheel odometry](#wheel-odometry)
- [EKF odometry](#ekf-odometry)
- [ICP odometry](#wheeicp-odometry)
- [SLAM pose ](#slam-pose-output)
- [2D maps](#2d-maps)
- [Discussion](#discussion)

## Use this package
1. Clone respitory
    ```bash
    cd ~
    git clone -b lab1 https://github.com/phattanaratjeedjeen-sudo/mobile_robot.git
    cd ~/mobile_robot
    ```
2. Build workspace
    ```bash
    colcon build && source install/setup.bash
    ```
3. Environment setup
    ```bash
    echo "source ~/mobile_robot/install/setup.bash" >> ~/.bashrc  
    source ~/.bashrc
    ```
4. Usage
    ```bash
    ros2 launch lab1 [method].launch.py seq:=[xx]
    ```
    - Available method: wheel, ekf, icp, slam
    - Available seq: 00, 01, 02
    
    Example
    ```bash
    ros2 launch lab1 ekf.launch.py seq:=02
    ```
## Trajectories

### Wheel odometry
- ref: [diffdrive odometry](https://robotics.caltech.edu/wiki/images/d/d5/DiffDriveOdometry.pdf)
![Diffdrive model](images/diffdrive.png)
### EKF odometry

### IPC odometry

### SLAM pose output


## 2D maps


## Discussion
 
