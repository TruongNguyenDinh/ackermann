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
    wheelbase = LaunchConfiguration('wheelbase')

    return LaunchDescription([
        DeclareLaunchArgument(
            'wheelbase', default_value='0.3187',
            description='Measured front-to-rear axle spacing in meters'),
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
            'Keyboard teleop needs its own terminal: '
            'ros2 run teleop_twist_keyboard teleop_twist_keyboard '
            '--ros-args -r cmd_vel:=/cmd_vel')),
    ])
