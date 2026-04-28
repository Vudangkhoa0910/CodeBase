#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    use_tls_arg = DeclareLaunchArgument(
        'use_tls',
        default_value='false',
        description='Enable TLS/SSL for MQTT connection'
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='robot_param.yaml',
        description='Configuration file name'
    )
    
    package_share = FindPackageShare('mqtt_bridge')
    
    config_file_path = PathJoinSubstitution([
        package_share,
        'config',
        LaunchConfiguration('config_file')
    ])
    
    tls_config_path = PathJoinSubstitution([
        package_share,
        'config',
        'tls_params.yaml'
    ])
    
    mqtt_bridge_node = Node(
        package='mqtt_bridge',
        executable='mqtt_bridge_node_bulldog',
        name='mqtt_bridge_bulldog',
        output='log',
        respawn=True,
        respawn_delay=5.0,
        parameters=[
            config_file_path,
            {'use_tls': LaunchConfiguration('use_tls')}
        ],
    )
    
    return LaunchDescription([
        use_tls_arg,
        config_file_arg,
        mqtt_bridge_node
    ])
