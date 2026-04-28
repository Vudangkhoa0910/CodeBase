#!/usr/bin/env python3
"""
Sensor Fusion Toggle GPS Launch File - ROS2

Port from ROS1: sensor_fusion_toggle_gps.launch

Features:
- EKF-based sensor fusion (IMU + GPS + Odometry)
- Toggle GPS on/off via /fusion_gps_enable topic
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    sensor_fusion_toggle_gps_node = Node(
        package='sensor_fusion',
        executable='sensor_fusion_toggle_gps_node',
        name='sensor_fusion_toggle_gps_node',
        output='log',
        respawn=True
    )

    return LaunchDescription([
        sensor_fusion_toggle_gps_node
    ])
