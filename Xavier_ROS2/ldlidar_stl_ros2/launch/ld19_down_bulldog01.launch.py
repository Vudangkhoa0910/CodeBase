#!/usr/bin/env python3
"""
LiDAR DOWN launch file for Bulldog01 - ROS2

Port từ ROS1: lidar_front_down.launch

Hardware:
- Port: /dev/ttyLIDAR_DOWN
- Baudrate: 230400
- Topic: scan/lidar2d/down
- Frame: base_laser_2
- Angle crop: 180-360 degrees
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # LDROBOT LiDAR DOWN publisher node
    # Exact match với ROS1 lidar_front_down.launch
    ldlidar_node = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='LD19_2',  # Same name as ROS1
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': 'scan/lidar2d/down'},  # Match ROS1
            {'frame_id': 'base_laser_2'},  # Match ROS1
            {'port_name': '/dev/ttyLIDAR_DOWN'},  # Match ROS1
            {'port_baudrate': 230400},  # Match ROS1
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': True},
            {'angle_crop_min': 180.0},  # Match ROS1
            {'angle_crop_max': 360.0},  # Match ROS1
        ]
    )

    # Static transform for LiDAR DOWN
    # From ROS1: args="0.355 0.0 -0.051 1.57 3.14 0 base_link base_laser_2 50"
    tf_base_to_laser_2 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_2',
        arguments=['--x', '0.355', '--y', '0.0', '--z', '-0.051',
                   '--yaw', '1.57', '--pitch', '3.14', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'base_laser_2']
    )

    # Define LaunchDescription variable
    ld = LaunchDescription()
    ld.add_action(ldlidar_node)
    ld.add_action(tf_base_to_laser_2)

    return ld
