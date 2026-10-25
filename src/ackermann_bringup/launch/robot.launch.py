"""Start the existing saved-map localization and Nav2 stack once."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    navigation_share = get_package_share_directory('ackermann_navigation')
    localization_launch = os.path.join(
        navigation_share, 'launch', 'bringup_localization.launch.py')
    nav2_params = os.path.join(
        navigation_share, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'wheelbase', default_value='0.3187',
            description='Measured front-to-rear axle spacing in meters'),
        DeclareLaunchArgument(
            'params_file', default_value=nav2_params,
            description='Existing Nav2 configuration file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                'wheelbase': LaunchConfiguration('wheelbase'),
                'params_file': LaunchConfiguration('params_file'),
            }.items(),
        ),
    ])
