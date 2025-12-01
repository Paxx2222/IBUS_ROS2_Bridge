#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package directory
    pkg_share = FindPackageShare(package='ibus_bridge').find('ibus_bridge')
    
    # Declare launch arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyS0',
        description='Serial port for I-Bus connection'
    )
    
    baud_arg = DeclareLaunchArgument(
        'baud',
        default_value='115200',
        description='Serial baud rate'
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([pkg_share, 'ibus_bridge_config.yaml']),
        description='Path to configuration file'
    )
    
    # Get launch configurations
    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud')
    config_file = LaunchConfiguration('config_file')
    
    # Log startup information
    log_info = LogInfo(
        msg=['Starting I-Bus Bridge with port: ', port, ', baud: ', baud]
    )
    
    # Create the node
    ibus_bridge_node = Node(
        package='ibus_bridge',
        executable='ibus_bridge_node',
        name='ibus_bridge_node',
        parameters=[config_file, {
            'port': port,
            'baud': baud
        }],
        output='screen',
        emulate_tty=True,
        remappings=[
            ('/ibus/channels', '/ibus/channels'),
            ('/ibus/health', '/ibus/health'),
            ('/diagnostics', '/diagnostics')
        ]
    )
    
    return LaunchDescription([
        port_arg,
        baud_arg,
        config_file_arg,
        log_info,
        ibus_bridge_node
    ])






