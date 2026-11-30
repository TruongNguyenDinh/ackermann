#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    channel_type =  LaunchConfiguration('channel_type', default='serial')
    serial_port = LaunchConfiguration('serial_port', default='/dev/ttyUSB0')
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='115200')
    frame_id = LaunchConfiguration('frame_id', default='laser')
    inverted = LaunchConfiguration('inverted', default='false')
    angle_compensate = LaunchConfiguration('angle_compensate', default='true')
    # Let the SDK choose the A1's typical mode unless an override is supplied.
    scan_mode = LaunchConfiguration('scan_mode', default='')
    startup_retries = LaunchConfiguration('startup_retries', default='3')
    startup_retry_delay_ms = LaunchConfiguration('startup_retry_delay_ms', default='1000')
    device_info_timeout_ms = LaunchConfiguration('device_info_timeout_ms', default='5000')
    
    return LaunchDescription([

        DeclareLaunchArgument(
            'channel_type',
            default_value=channel_type,
            description='Specifying channel type of lidar'),
        
        DeclareLaunchArgument(
            'serial_port',
            default_value=serial_port,
            description='Specifying usb port to connected lidar'),

        DeclareLaunchArgument(
            'serial_baudrate',
            default_value=serial_baudrate,
            description='Specifying usb port baudrate to connected lidar'),
        
        DeclareLaunchArgument(
            'frame_id',
            default_value=frame_id,
            description='Specifying frame_id of lidar'),

        DeclareLaunchArgument(
            'inverted',
            default_value=inverted,
            description='Specifying whether or not to invert scan data'),

        DeclareLaunchArgument(
            'angle_compensate',
            default_value=angle_compensate,
            description='Specifying whether or not to enable angle_compensate of scan data'),
        DeclareLaunchArgument(
            'scan_mode',
            default_value=scan_mode,
            description='Specifying scan mode of lidar'),
        DeclareLaunchArgument(
            'startup_retries',
            default_value=startup_retries,
            description='Number of bounded startup attempts'),
        DeclareLaunchArgument(
            'startup_retry_delay_ms',
            default_value=startup_retry_delay_ms,
            description='Delay between lidar startup attempts in milliseconds'),
        DeclareLaunchArgument(
            'device_info_timeout_ms',
            default_value=device_info_timeout_ms,
            description='Timeout for the initial lidar device-info request in milliseconds'),


        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{'channel_type':channel_type,
                         'serial_port': serial_port, 
                         'serial_baudrate': serial_baudrate, 
                         'frame_id': frame_id,
                         'inverted': inverted, 
                         'angle_compensate': angle_compensate,
                         'scan_mode': scan_mode,
                         'startup_retries': startup_retries,
                         'startup_retry_delay_ms': startup_retry_delay_ms,
                         'device_info_timeout_ms': device_info_timeout_ms}],
            respawn=True,
            respawn_delay=2.0,
            output='screen'),
    ])

