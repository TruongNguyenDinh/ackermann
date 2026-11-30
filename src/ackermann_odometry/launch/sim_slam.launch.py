import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # =========================================================
    # Launch arguments
    # =========================================================

    slam_params_file = LaunchConfiguration('slam_params_file')
    slam_executable = LaunchConfiguration('slam_executable')
    wheelbase = LaunchConfiguration('wheelbase')

    # =========================================================
    # Package description
    # =========================================================

    description_pkg = get_package_share_directory(
        'ackermann_description'
    )
    odometry_pkg = get_package_share_directory(
        'ackermann_odometry'
    )

    description_launch = os.path.join(
        description_pkg,
        'launch',
        'model.launch.py'
    )

    default_mapping_config = os.path.join(
        odometry_pkg,
        'config',
        'slam.yaml'
    )

    # =========================================================
    # Ackermann odometry
    # =========================================================

    odom_node = Node(
        package='ackermann_odometry_cpp',
        executable='ackermann_odometry',
        name='ackermann_odometry',
        output='screen',
    )

    # An empty slam_map_file keeps map_file_name from slam_params_file.
    slam_node = Node(
        package='slam_toolbox',
        executable=slam_executable,
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file],
        remappings=[
            ('scan', '/scan')
        ],
        condition=LaunchConfigurationEquals('slam_map_file', ''),
    )

    slam_node_with_map = Node(
        package='slam_toolbox',
        executable=slam_executable,
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {'map_file_name': LaunchConfiguration('slam_map_file')},
        ],
        remappings=[
            ('scan', '/scan')
        ],
        condition=LaunchConfigurationNotEquals('slam_map_file', ''),
    )

    # =========================================================
    # Launch description first
    # =========================================================

    start_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            description_launch
        ),
        launch_arguments={
            'wheelbase': wheelbase,
            'publish_joint_states': 'false',
            'launch_rviz': 'false',
        }.items(),
    )

    start_odom = TimerAction(
        period=3.0,
        actions=[
            odom_node
        ]
    )

    start_slam = TimerAction(
        period=6.0,
        actions=[
            slam_node,
            slam_node_with_map,
        ]
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_mapping_config,
            description='File config cho slam_toolbox (mapping hoac localization)'
        ),
        DeclareLaunchArgument(
            'slam_executable',
            default_value='async_slam_toolbox_node',
            description=(
                'async_slam_toolbox_node (mapping) hoac '
                'localization_slam_toolbox_node (localization)')
        ),
        DeclareLaunchArgument(
            'wheelbase',
            default_value='0.3187',
            description='Wheelbase in meters, passed to the robot Xacro',
        ),
        DeclareLaunchArgument(
            'slam_map_file',
            default_value='',
            description=(
                'Serialized slam_toolbox map path without extension; '
                'empty uses map_file_name from slam_params_file')
        ),

        start_description,
        start_odom,
        start_slam,
    ])
