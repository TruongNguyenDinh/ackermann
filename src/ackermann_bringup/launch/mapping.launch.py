"""Build a map with the real car, driven by teleop from another computer.

Every node that runs is listed in this file:
robot model (TF), MCU bridge, LiDAR, wheel odometry, cmd_vel converter,
slam_toolbox in mapping mode, and Nav2 (nav:=false to skip it), so goals
can be sent while the map is still being built. Robot dimensions come from
ackermann_description/config/robot.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package, *path):
    """Return the path of a file installed by a package."""
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    robot_yaml = share('ackermann_description', 'config', 'robot.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('mcu_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('mcu_baud', default_value='460800'),
        DeclareLaunchArgument(
            'left_encoder_sign', default_value='-1',
            description='Set to -1 if the left encoder count decreases while driving forward'),
        DeclareLaunchArgument(
            'right_encoder_sign', default_value='1',
            description='Set to -1 if the right encoder count decreases while driving forward'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument(
            'nav', default_value='true',
            description='Start Nav2 on the growing map (goals from RViz while mapping)'),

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
        # Keyboard teleop jumps straight to full speed, so ramp speed and steering
        # here: m/s^2 for speed, rad/s for steering. Tune these on the car.
        Node(
            package='ackermann_kinematics', executable='ackermann_kinematics',
            name='ackermann_kinematics', output='screen',
            parameters=[robot_yaml, {
                'max_acceleration': 0.5,
                'max_deceleration': 1.0,
                'max_steering_rate': 0.4,
            }],
        ),

        # Give the LiDAR and odometry a few seconds to start before SLAM needs them.
        TimerAction(period=6.0, actions=[
            Node(
                package='slam_toolbox', executable='async_slam_toolbox_node',
                name='slam_toolbox', output='screen',
                parameters=[share('ackermann_odometry', 'config', 'slam.yaml')],
            ),
        ]),

        # Nav2 plans on slam_toolbox's live /map; unknown space is allowed.
        TimerAction(period=15.0, condition=IfCondition(LaunchConfiguration('nav')), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    share('ackermann_navigation', 'launch', 'nav2_bringup.launch.py')),
            ),
        ]),

        LogInfo(msg=(
            'Run keyboard teleop from the remote computer in the same ROS 2 domain: '
            'ros2 run teleop_twist_keyboard teleop_twist_keyboard '
            '--ros-args -r cmd_vel:=/cmd_vel')),
    ])
