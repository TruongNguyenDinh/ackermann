"""Drive the real car on its own: localize on a saved map and run Nav2.

Every node that runs is listed in this file:
robot model (TF), MCU bridge, LiDAR, wheel odometry, cmd_vel converter,
slam_toolbox in localization mode, and Nav2. Robot dimensions come from
ackermann_description/config/robot.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package, *path):
    """Return the path of a file installed by a package."""
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    robot_yaml = share('ackermann_description', 'config', 'robot.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_map_file', default_value='/home/rosdev/ros2_ws/src/maps/my_map',
            description='Saved slam_toolbox map (pose graph) path, without file extension'),
        DeclareLaunchArgument(
            'params_file',
            default_value=share('ackermann_navigation', 'config', 'nav2_params.yaml'),
            description='Nav2 configuration file'),
        DeclareLaunchArgument('mcu_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('mcu_baud', default_value='460800'),
        DeclareLaunchArgument(
            'left_encoder_sign', default_value='-1',
            description='Set to -1 if the left encoder count decreases while driving forward'),
        DeclareLaunchArgument(
            'right_encoder_sign', default_value='1',
            description='Set to -1 if the right encoder count decreases while driving forward'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),

        # Robot model: fixed TF from base_footprint to the LiDAR, IMU and wheels.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                share('ackermann_description', 'launch', 'model.launch.py')),
            launch_arguments={'publish_joint_states': 'false', 'launch_rviz': 'false'}.items(),
        ),

        # ESP32 link: publishes /joint_states and /imu/data, sends wheel commands.
        Node(
            package='ackermann_mcu_bridge', executable='mcu_bridge',
            name='mcu_bridge', output='screen',
            parameters=[robot_yaml, {
                'port': LaunchConfiguration('mcu_port'),
                'baud_rate': ParameterValue(LaunchConfiguration('mcu_baud'), value_type=int),
                'left_encoder_sign': ParameterValue(
                    LaunchConfiguration('left_encoder_sign'), value_type=int),
                'right_encoder_sign': ParameterValue(
                    LaunchConfiguration('right_encoder_sign'), value_type=int),
            }],
        ),

        # LiDAR: publishes /scan in frame "laser".
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share('sllidar_ros2', 'launch', 'sllidar_a1_launch.py')),
            launch_arguments={
                'serial_port': LaunchConfiguration('lidar_port'),
                'frame_id': 'laser',
            }.items(),
        ),

        # Wheel odometry: /odom and TF odom -> base_footprint.
        Node(
            package='ackermann_odometry_cpp', executable='ackermann_odometry',
            name='ackermann_odometry', output='screen',
            parameters=[robot_yaml],
        ),

        # /cmd_vel -> steering angles and rear wheel speeds for the bridge.
        Node(
            package='ackermann_kinematics', executable='ackermann_kinematics',
            name='ackermann_kinematics', output='screen',
            parameters=[robot_yaml],
        ),

        # Localization on the saved map: publishes /map and TF map -> odom.
        # Started a few seconds later so the LiDAR and odometry are running.
        TimerAction(period=6.0, actions=[
            Node(
                package='slam_toolbox', executable='localization_slam_toolbox_node',
                name='slam_toolbox', output='screen',
                parameters=[
                    share('ackermann_navigation', 'config', 'slam.yaml'),
                    {'map_file_name': LaunchConfiguration('slam_map_file')},
                ],
            ),
        ]),

        # Nav2 needs /scan, /odom, /map and map -> odom before its costmaps start.
        TimerAction(period=15.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share('ackermann_navigation', 'launch', 'nav2_bringup.launch.py')),
                launch_arguments={'params_file': LaunchConfiguration('params_file')}.items(),
            ),
        ]),
    ])
