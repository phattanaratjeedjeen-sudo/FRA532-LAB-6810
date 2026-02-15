import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    launch_description = LaunchDescription()

    seq_arg = DeclareLaunchArgument(
        'seq',
        default_value='00',
        description='Bag sequence number (e.g., 00, 01, 02)'
    )

    package_name = "lab1"
    use_sim_time = True
    seq = LaunchConfiguration('seq')
    rviz_path_icp = os.path.join(get_package_share_directory(package_name), "rviz", "icp.rviz")
    rviz_path_slam = os.path.join(get_package_share_directory(package_name), "rviz", "slam.rviz")
    bag_path = [os.path.join(os.path.expanduser("~"), "FRA532-LAB-6810", "FRA532_LAB1_DATASET"), '/fibo_floor3_seq', seq]
    plot_path = os.path.join(get_package_share_directory(package_name), "plotjuggler", "bringup.xml")
    slam_params_path = os.path.join(get_package_share_directory(package_name), "config", "mapper_params_online_sync.yaml")

    plot = ExecuteProcess(
        cmd=['ros2', 'run', 'plotjuggler', 'plotjuggler', '-l', plot_path],
        output='screen'
    )

    bag_play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag_path, '--clock',],
        output='screen'
    )

    wheel_odom_node = Node(
        package=package_name,
        executable='wheel_odom.py',
        name='wheel_odom_node',
        output='screen',
        namespace='wheel',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ekf_node = Node(
        package=package_name,
        executable='ekf_odom.py',
        name='ekf_odom_node',
        output='screen',
        namespace='ekf',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    icp_odom_node = Node(
        package=package_name,
        executable='icp_odom.py',
        name='icp_odom_node',
        output='screen',
        namespace='icp',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    slam = Node(
        parameters=[slam_params_path, {'use_sim_time': use_sim_time}],
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )
        
    tf_slam = Node(
        package=package_name,
        executable='robot_tf_slam.py',
        name='robot_tf_slam_node',
        output='screen',
        namespace='wheel',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    tf_icp = Node(
        package=package_name,
        executable='robot_tf_icp.py',
        name='robot_tf_icp_node',
        output='screen',
        namespace='icp',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    path_node = Node(
        package=package_name,
        executable='path.py',
        name=f'path_node',
        namespace='icp',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    mapper_node = Node(
        package=package_name,
        executable='mapper.py',
        name=f'mapper_node',
        namespace='icp',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    rviz_icp = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_path_icp, '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    rviz_slam = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_path_slam, '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    launch_description.add_action(seq_arg)
    launch_description.add_action(bag_play)
    launch_description.add_action(wheel_odom_node)
    launch_description.add_action(ekf_node)
    launch_description.add_action(icp_odom_node)
    launch_description.add_action(rviz_icp)
    launch_description.add_action(rviz_slam)
    launch_description.add_action(slam)
    launch_description.add_action(tf_slam)
    launch_description.add_action(tf_icp)
    launch_description.add_action(plot)
    launch_description.add_action(path_node)
    launch_description.add_action(mapper_node)

    return launch_description