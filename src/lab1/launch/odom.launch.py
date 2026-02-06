import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():

    package_name = "lab1"
    
    # Path to the bag file
    bag_path = os.path.join(os.path.expanduser("~"), "mobile_robot", "FRA532_LAB1_DATASET", "fibo_floor3_seq00")

    # Path to RViz config file
    rviz_config_path = os.path.join(get_package_share_directory(package_name), "rviz", "config.rviz")

    # ROS2 bag play
    bag_play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag_path],
        output='screen'
    )

    # wheel_pose copy.py node
    wheel_odom_node = Node(
        package=package_name,
        executable='wheel_pose2.py',
        name='wheel_odom_node',
        output='screen'
    )

    rviz = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_config_path],
        output='screen',
    )

    launch_description = LaunchDescription()

    # Add launch actions
    launch_description.add_action(bag_play)
    launch_description.add_action(wheel_odom_node)
    launch_description.add_action(rviz) 

    return launch_description
