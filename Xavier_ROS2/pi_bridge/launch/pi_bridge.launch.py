#!/usr/bin/env python3
"""
pi_bridge.launch.py — Launch bridge node kết nối Pi ROS1 ↔ Xavier ROS2
Include file này trong bulldog01_embedded_only.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pi_bridge',
            executable='pi_bridge_client',
            name='pi_bridge_client',
            output='screen',
            respawn=True,
            respawn_delay=5.0,
            parameters=[{
                'pi_host': '192.169.2.1',
                'pi_port': 9191,
            }],
        ),
    ])
