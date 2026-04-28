#!/usr/bin/env python3
"""
Launch: Camera Reader Node
Đọc RTSP streams từ direct camera IPs (192.169.2.x) → publish CompressedImage ROS2 topics.

Usage:
  ros2 launch behaviour_cloning_ros2 camera_reader.launch.py
  ros2 launch behaviour_cloning_ros2 camera_reader.launch.py enable_left:=false enable_right:=false enable_back:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('publish_rate', default_value='30',
                              description='Hz publish CompressedImage to ROS2'),
        DeclareLaunchArgument('jpeg_quality', default_value='85',
                              description='JPEG quality 0-100'),
        DeclareLaunchArgument('enable_front', default_value='true'),
        DeclareLaunchArgument('enable_left',  default_value='true'),
        DeclareLaunchArgument('enable_right', default_value='true'),
        DeclareLaunchArgument('enable_back',  default_value='true'),

        Node(
            package='behaviour_cloning_ros2',
            executable='camera_reader_node.py',
            name='camera_reader_node',
            output='screen',
            parameters=[{
                'publish_rate': LaunchConfiguration('publish_rate'),
                'jpeg_quality': LaunchConfiguration('jpeg_quality'),
                'enable_front': LaunchConfiguration('enable_front'),
                'enable_left':  LaunchConfiguration('enable_left'),
                'enable_right': LaunchConfiguration('enable_right'),
                'enable_back':  LaunchConfiguration('enable_back'),
            }],
        ),
    ])
