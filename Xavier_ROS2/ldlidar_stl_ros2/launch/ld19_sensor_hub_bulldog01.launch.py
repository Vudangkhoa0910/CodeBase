#!/usr/bin/env python3
"""
Launch file for bulldog01 SENSOR_HUB with LiDAR + Sonar on same serial port.

Hardware Configuration:
- Port: /dev/ttySENSOR_HUB (or /dev/ttyLIDAR_UP)
- Baudrate: 1000000 (1Mbps)
- Sensor Hub includes:
  - LD19 LiDAR data
  - 4 Sonar sensors: back(id_0), left(id_1), right(id_2), front_down(id_3)

This matches the ROS1 bulldog01 configuration.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    port_name_arg = DeclareLaunchArgument(
        'port_name',
        default_value='/dev/ttySENSOR_HUB',
        description='Serial port for SENSOR_HUB'
    )
    
    enable_sonar_arg = DeclareLaunchArgument(
        'enable_sonar',
        default_value='true',
        description='Enable sonar reading from serial stream'
    )

    # LDROBOT LiDAR + Sonar publisher node
    ldlidar_node = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='sensor_hub_node',
        output='log',
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': '/scan/lidar2d/up'},
            {'frame_id': 'lidar2d_up_link'},
            {'port_name': LaunchConfiguration('port_name')},
            {'port_baudrate': 1000000},  # 1Mbps for SENSOR_HUB
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': False},
            {'angle_crop_min': 0.0},
            {'angle_crop_max': 0.0},
            # Sonar configuration
            {'enable_sonar': True},
            {'num_sensor': 4},
            {'sonar_frame_back': 'sonar_back_link'},
            {'sonar_frame_left': 'sonar_left_link'},
            {'sonar_frame_right': 'sonar_right_link'},
            {'sonar_frame_front_down': 'sonar_front_down_link'},
        ]
    )

    # COMBINED Static Transform Publisher - saves ~30% CPU vs 5 separate processes
    # All TF frames published from a single node
    combined_static_tf = Node(
        package='safety',
        executable='combined_static_tf.py',
        name='combined_static_tf_publisher',
        output='log'
    )

    # Define LaunchDescription variable
    ld = LaunchDescription()
    
    ld.add_action(port_name_arg)
    ld.add_action(enable_sonar_arg)
    ld.add_action(ldlidar_node)
    ld.add_action(combined_static_tf)

    return ld
