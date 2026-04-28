#!/usr/bin/env python3
"""
Drive Source Manager Launch File for Bulldog01 ROS2
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Get package share directory
    pkg_dir = get_package_share_directory('drive_source_manager')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    
    # Drive Source Manager Node
    dsm_node = Node(
        package='drive_source_manager',
        executable='dsm_node.py',
        name='drive_source_manager',
        output='screen',
        parameters=[params_file],
        respawn=True
    )
    
    return LaunchDescription([
        dsm_node
    ])
