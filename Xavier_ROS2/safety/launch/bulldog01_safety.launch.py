#!/usr/bin/env python3
"""
Bulldog01 Complete Launch - ROS2

Port chính xác từ ROS1 bulldog01 launch files.

Architecture:
  1. ldlidar_stl_ros2 (SENSOR_HUB) → /scan/lidar2d/up + /sonar/*
  2. laserscan_multi_merger → /scan_multi
  3. laser_filtered_medfilt → /filtered/laser_scan/topic
  4. safety_bulldog01_ros2 → /safety_limit_speed

Hardware:
  - Serial port /dev/ttySENSOR_HUB @ 1Mbps (LiDAR + Sonar)
  - KHÔNG dùng CAN bus cho sonar
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ==============================
    # Launch Arguments
    # ==============================
    
    sensor_hub_port_arg = DeclareLaunchArgument(
        'sensor_hub_port',
        default_value='/dev/ttySENSOR_HUB',
        description='Serial port for SENSOR_HUB (LiDAR + Sonar) @ 1Mbps'
    )
    
    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='false',
        description='Enable RViz visualization'
    )
    
    # ==============================
    # TF Static Transforms
    # ==============================
    
    # LiDAR up frame (giống ROS1: base_link → base_laser)
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        # args: x y z yaw pitch roll parent_frame child_frame
        arguments=['0.355', '0.0', '0.0', '1.57', '0', '0', 
                   'base_link', 'base_laser']
    )
    
    # Sonar frames (theo config sonar.yaml ROS1)
    tf_sonar_back = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_back',
        arguments=['-0.35', '0', '0.1', '3.14159', '0', '0',
                   'base_link', 'sonar_back_link']
    )
    
    tf_sonar_left = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_left',
        arguments=['0', '0.30', '0.1', '1.5708', '0', '0',
                   'base_link', 'sonar_left_link']
    )
    
    tf_sonar_right = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_right',
        arguments=['0', '-0.30', '0.1', '-1.5708', '0', '0',
                   'base_link', 'sonar_right_link']
    )
    
    tf_sonar_front_down = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_front_down',
        arguments=['0.35', '0', '0.05', '0', '1.5708', '0',
                   'base_link', 'sonar_front_down_link']
    )
    
    # ==============================
    # LiDAR + Sonar Driver (SENSOR_HUB)
    # ==============================
    
    # ldlidar_stl_ros2 với sonar support
    # Port từ ROS1 lidar_front_up_demo.launch
    ldlidar_sensor_hub = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='lidar_front_up_demo',  # Giữ tên như ROS1
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': 'scan/lidar2d/up'},
            {'frame_id': 'base_laser'},
            {'port_name': LaunchConfiguration('sensor_hub_port')},
            {'port_baudrate': 1000000},  # 1Mbps
            # Sensor number = 4 (back, left, right, front_down)
            {'sensor_number': 4},
            # laser_scan_dir: True = counterclockwise (matches ld_sonar.launch production ROS1)
            {'laser_scan_dir': True},
            # NO angle crop - same as ld_sonar.launch in ROS1 production
            # Box filter in merger handles robot body self-detections
            {'enable_angle_crop_func': False},
            {'angle_crop_min': 180.0},
            {'angle_crop_max': 360.0},
            # Sonar config từ sonar.yaml
            {'enable_sonar': True},
            {'sonar_frame_back': 'sonar_back_link'},
            {'sonar_frame_left': 'sonar_left_link'},
            {'sonar_frame_right': 'sonar_right_link'},
            {'sonar_frame_front_down': 'sonar_front_down_link'},
        ]
    )
    
    # ==============================
    # Safety Pipeline
    # ==============================
    
    # 1. Laser scan merger (thay thế ira_laser_tools)
    laserscan_merger = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        output='screen',
        parameters=[{
            'destination_frame': 'base_link',
            'scan_destination_topic': '/scan_multi',
            'cloud_destination_topic': '/merged_cloud',
            # Topics to merge (LiDAR + sonar converted to LaserScan)
            'laserscan_topics': '/scan/lidar2d/up /laser_scan/back /laser_scan/sonar_left /laser_scan/sonar_right /laser_scan/front_sonar_down',
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0175,
            'scan_time': 0.0333,
            'range_min': 0.30,  # Matches ROS1 ira_laser_tools config
            'range_max': 10.0,
        }]
    )
    
    # 2. Median filter (giống ROS1 laser_filtered_medfilt.py)
    median_filter = Node(
        package='safety',
        executable='laser_filtered_medfilt.py',
        name='laser_scan_median_filter_node',  # Giữ tên như ROS1
        output='screen',
        parameters=[{
            'input_topic': '/scan_multi',
            'output_topic': '/filtered/laser_scan/topic',
            'kernel_size': 5,
        }]
    )
    
    # 3. Safety node (port từ ROS1 safety.py)
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01_ros2.py',
        name='safety',  # Giữ tên như ROS1
        output='screen',
    )
    
    # ==============================
    # Launch Description
    # ==============================
    
    return LaunchDescription([
        # Arguments
        sensor_hub_port_arg,
        enable_rviz_arg,
        
        # TF frames
        tf_base_to_laser,
        tf_sonar_back,
        tf_sonar_left,
        tf_sonar_right,
        tf_sonar_front_down,
        
        # LiDAR + Sonar driver
        ldlidar_sensor_hub,
        
        # Safety pipeline
        laserscan_merger,
        median_filter,
        safety_node,
    ])
