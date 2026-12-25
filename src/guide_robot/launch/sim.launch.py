"""Full simulation: Gazebo + robot + bridge + safety + twist_mux + EKF."""
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = FindPackageShare('guide_robot')
    pkg_path = get_package_share_directory('guide_robot')
    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(
            pkg_path, 'worlds', 'hallway_stair.sdf')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, 'launch', 'description.launch.py'])),
            launch_arguments={'use_sim_time': 'true', 'rviz': rviz}.items(),
        ),

        ExecuteProcess(cmd=['gz', 'sim', '-r', '-v', '3', world], output='screen'),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'guide_robot', '-topic', 'robot_description',
                        '-x', LaunchConfiguration('x'), '-y', '0', '-z', '0.02']),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(pkg_path, 'config', 'bridge.yaml')}]),

        Node(package='twist_mux', executable='twist_mux', output='screen',
             remappings=[('/cmd_vel_out', '/cmd_vel')],
             parameters=[os.path.join(pkg_path, 'config', 'twist_mux.yaml')]),

        Node(package='guide_robot', executable='cliff_safety_node.py', output='screen',
             parameters=[os.path.join(pkg_path, 'config', 'safety.yaml'), {'use_sim_time': True}]),

        Node(package='robot_localization', executable='ekf_node', output='screen',
             parameters=[os.path.join(pkg_path, 'config', 'ekf.yaml'), {'use_sim_time': True}]),
    ])
