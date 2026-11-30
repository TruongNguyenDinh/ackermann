"""Start the existing robot, odometry, mapping SLAM, and command converter."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    odometry_share = get_package_share_directory('ackermann_odometry')
    mapping_launch = os.path.join(
        odometry_share, 'launch', 'sim_slam.launch.py')
    mapping_params = os.path.join(odometry_share, 'config', 'slam.yaml')
    lidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch', 'sllidar_a1_launch.py')
    wheelbase = LaunchConfiguration('wheelbase')

    return LaunchDescription([
        DeclareLaunchArgument(
            'wheelbase', default_value='0.3187',
            description='Measured front-to-rear axle spacing in meters'),
        DeclareLaunchArgument('mcu_port', default_value='/dev/ttyS0'),
        DeclareLaunchArgument('mcu_baud', default_value='460800'),
        DeclareLaunchArgument(
            'left_encoder_sign', default_value='1',
            description='Set to -1 if the left encoder count decreases while driving forward'),
        DeclareLaunchArgument(
            'right_encoder_sign', default_value='-1',
            description='Set to -1 if the right encoder count decreases while driving forward'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        Node(
            package='ackermann_mcu_bridge', executable='mcu_bridge',
            name='mcu_bridge', output='screen',
            parameters=[{
                'port': LaunchConfiguration('mcu_port'),
                'baud_rate': ParameterValue(
                    LaunchConfiguration('mcu_baud'), value_type=int),
                'left_encoder_sign': ParameterValue(
                    LaunchConfiguration('left_encoder_sign'), value_type=int),
                'right_encoder_sign': ParameterValue(
                    LaunchConfiguration('right_encoder_sign'), value_type=int),
                'wheelbase': ParameterValue(wheelbase, value_type=float),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),
            launch_arguments={
                'serial_port': LaunchConfiguration('lidar_port'),
                'frame_id': 'laser',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapping_launch),
            launch_arguments={
                'slam_params_file': mapping_params,
                'slam_executable': 'async_slam_toolbox_node',
                'wheelbase': wheelbase,
            }.items(),
        ),
        Node(
            package='ackermann_kinematics',
            executable='ackerman_kinematic',
            name='ackerman_kinematic',
            output='screen',
            parameters=[{
                'wheelbase': ParameterValue(wheelbase, value_type=float),
            }],
        ),
        LogInfo(msg=(
            'Run keyboard teleop from the remote computer in the same ROS 2 domain: '
            'ros2 run teleop_twist_keyboard teleop_twist_keyboard '
            '--ros-args -r cmd_vel:=/cmd_vel')),
    ])
