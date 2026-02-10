import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    launch_description = LaunchDescription()

    seq = LaunchConfiguration('seq')
    seq_arg = DeclareLaunchArgument(
        'seq',
        default_value='00',
        description='Bag sequence number (e.g., 00, 01, 02)'
    )
    
    package_name = "lab1"
    use_sim_time = True

    rviz_path = os.path.join(get_package_share_directory(package_name), "rviz", "slam.rviz")
    slam_params_path = os.path.join(get_package_share_directory(package_name), "config", "mapper_params_online_sync.yaml")
    bag_path = [os.path.join(os.path.expanduser("~"), "FRA532-LAB-6810", "FRA532_LAB1_DATASET"), '/fibo_floor3_seq', seq]

 
    bag_play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag_path, '--clock',],
        output='screen'
    )

    odom_node = Node(
        package=package_name,
        executable='wheel_odom.py',
        name='wheel_odom_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ekf_slam_node = Node(
        package=package_name,
        executable='slam_odom.py',
        name='slam_odom_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
        
    path_node = Node(
        package=package_name,
        executable='path.py',
        name='path_node',
        namespace='slam',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    tf_node = Node(
        package=package_name,
        executable='robot_tf.py',
        name='robot_tf_node',
        output='screen',
        namespace='slam',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    rviz = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_path, '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    slam = Node(
        parameters=[slam_params_path, {'use_sim_time': use_sim_time}],
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )

    launch_description.add_action(seq_arg)
    launch_description.add_action(bag_play)
    launch_description.add_action(odom_node)
    launch_description.add_action(ekf_slam_node)
    launch_description.add_action(path_node)
    launch_description.add_action(slam)
    launch_description.add_action(rviz)
    launch_description.add_action(tf_node)

    return launch_description