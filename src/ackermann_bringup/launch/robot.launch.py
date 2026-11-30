"""Start the existing saved-map localization and Nav2 stack once."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    navigation_share = get_package_share_directory('ackermann_navigation')
    localization_launch = os.path.join(
        navigation_share, 'launch', 'bringup_localization.launch.py')
    nav2_params = os.path.join(
        navigation_share, 'config', 'nav2_params.yaml')
    lidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch', 'sllidar_a1_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'wheelbase', default_value='0.3187',
            description='Measured front-to-rear axle spacing in meters'),
        DeclareLaunchArgument(
            'params_file', default_value=nav2_params,
            description='Existing Nav2 configuration file'),
        DeclareLaunchArgument(
            'slam_map_file', default_value='',
            description=(
                'Serialized slam_toolbox map path without extension; '
                'empty uses /home/rosdev/ros2_ws/src/maps/my_map from slam.yaml')),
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
                'wheelbase': ParameterValue(
                    LaunchConfiguration('wheelbase'), value_type=float),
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
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                'wheelbase': LaunchConfiguration('wheelbase'),
                'params_file': LaunchConfiguration('params_file'),
                'slam_map_file': LaunchConfiguration('slam_map_file'),
            }.items(),
        ),
    ])
