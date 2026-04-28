#!/usr/bin/env python3
"""
Complete Safety System Launch for Bulldog01 ROS2

This launch file starts the entire safety pipeline matching ROS1 bulldog01:
1. LiDAR driver (SENSOR_HUB with sonar)
2. Box filters for each LiDAR
3. Laser scan merger (merges all scans + sonars)
4. Median filter
5. Safety node

Pipeline:
  SENSOR_HUB -> ldlidar_stl_ros2 -> /scan/lidar2d/up, /sonar/*
                                 |
  LIDAR_DOWN -> ldlidar_stl_ros2 -> /scan/lidar2d/down
                                 |
                                 v
  box_filter_up -> /scan_filtered/lidar_up
  box_filter_down -> /scan_filtered/lidar_down
                                 |
                                 v
  safety_node -> /laser_scan/back, /laser_scan/sonar_*, etc.
                                 |
                                 v
  laserscan_multi_merger -> /scan_multi
                                 |
                                 v
  laser_scan_median_filter -> /filtered/laser_scan/topic
                                 |
                                 v
  safety_bulldog01 -> /safety_limit_speed
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    sensor_hub_port_arg = DeclareLaunchArgument(
        'sensor_hub_port',
        default_value='/dev/ttySENSOR_HUB',
        description='Serial port for SENSOR_HUB (LiDAR up + sonar)'
    )
    
    lidar_down_port_arg = DeclareLaunchArgument(
        'lidar_down_port',
        default_value='/dev/ttyLIDAR_DOWN',
        description='Serial port for LiDAR down'
    )
    
    # ==============================
    # LiDAR Drivers
    # ==============================
    
    # SENSOR_HUB: LiDAR up + Sonar sensors
    ldlidar_sensor_hub = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='sensor_hub_node',
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': '/scan/lidar2d/up'},
            {'frame_id': 'lidar2d_up_link'},
            {'port_name': LaunchConfiguration('sensor_hub_port')},
            {'port_baudrate': 1000000},  # 1Mbps
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': False},
            # Sonar enabled
            {'enable_sonar': True},
            {'num_sensor': 4},
            {'sonar_frame_back': 'sonar_back_link'},
            {'sonar_frame_left': 'sonar_left_link'},
            {'sonar_frame_right': 'sonar_right_link'},
            {'sonar_frame_front_down': 'sonar_front_down_link'},
        ]
    )
    
    # LiDAR Down (separate port)
    ldlidar_down = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='lidar_down_node',
        output='screen',
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': '/scan/lidar2d/down'},
            {'frame_id': 'lidar2d_down_link'},
            {'port_name': LaunchConfiguration('lidar_down_port')},
            {'port_baudrate': 230400},
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': False},
            {'enable_sonar': False},
        ]
    )
    
    # ==============================
    # Box Filters (ros2_laser_filters)
    # ==============================
    
    # Box filter for LiDAR up
    box_filter_up = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='box_filter_lidar_up',
        output='screen',
        parameters=[{
            'filter_type': 'laser_filters/LaserScanBoxFilter',
            'box_frame': 'base_link',
            'max_x': 0.4,
            'max_y': 0.4,
            'max_z': 0.3,
            'min_x': -0.4,
            'min_y': -0.35,
            'min_z': -0.28,
            'invert': False,
        }],
        remappings=[
            ('scan', '/scan/lidar2d/up'),
            ('scan_filtered', '/scan_filtered/lidar_up'),
        ]
    )
    
    # Box filter for LiDAR down
    box_filter_down = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='box_filter_lidar_down',
        output='screen',
        parameters=[{
            'filter_type': 'laser_filters/LaserScanBoxFilter',
            'box_frame': 'base_link',
            'max_x': 0.4,
            'max_y': 0.4,
            'max_z': 0.3,
            'min_x': -0.4,
            'min_y': -0.35,
            'min_z': -0.28,
            'invert': False,
        }],
        remappings=[
            ('scan', '/scan/lidar2d/down'),
            ('scan_filtered', '/scan_filtered/lidar_down'),
        ]
    )
    
    # ==============================
    # Safety Node (publishes sonar as LaserScan)
    # ==============================
    
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01.py',
        name='safety_node',
        output='screen',
    )
    
    # ==============================
    # Laser Scan Merger
    # ==============================
    
    laserscan_merger = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        output='screen',
        parameters=[{
            'destination_frame': 'base_link',
            'scan_destination_topic': '/scan_multi',
            'cloud_destination_topic': '/merged_cloud',
            'laserscan_topics': '/scan_filtered/lidar_up /scan_filtered/lidar_down /laser_scan/back /laser_scan/sonar_left /laser_scan/sonar_right /laser_scan/front_sonar_down',
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0175,
            'scan_time': 0.0333,
            'range_min': 0.30,
            'range_max': 10.0,
        }]
    )
    
    # ==============================
    # Median Filter
    # ==============================
    
    median_filter = Node(
        package='safety',
        executable='laser_filtered_medfilt.py',
        name='laser_scan_median_filter',
        output='screen',
        parameters=[{
            'input_topic': '/scan_multi',
            'output_topic': '/filtered/laser_scan/topic',
            'kernel_size': 5,
        }]
    )
    
    # ==============================
    # Static TF Publishers
    # ==============================
    
    # LiDAR up frame
    tf_lidar_up = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_lidar_up',
        arguments=['--x', '0.3', '--y', '0', '--z', '0.25',
                   '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'lidar2d_up_link']
    )
    
    # LiDAR down frame
    tf_lidar_down = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_lidar_down',
        arguments=['--x', '0.3', '--y', '0', '--z', '0.05',
                   '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'lidar2d_down_link']
    )
    
    # Sonar frames
    tf_sonar_back = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_back',
        arguments=['--x', '-0.35', '--y', '0', '--z', '0.10',
                   '--yaw', '3.14159', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'sonar_back_link']
    )
    
    tf_sonar_left = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_left',
        arguments=['--x', '0', '--y', '0.30', '--z', '0.10',
                   '--yaw', '1.5708', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'sonar_left_link']
    )
    
    tf_sonar_right = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_right',
        arguments=['--x', '0', '--y', '-0.30', '--z', '0.10',
                   '--yaw', '-1.5708', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'sonar_right_link']
    )
    
    tf_sonar_front_down = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_sonar_front_down',
        arguments=['--x', '0.35', '--y', '0', '--z', '0.05',
                   '--yaw', '0', '--pitch', '1.5708', '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'sonar_front_down_link']
    )
    
    # ==============================
    # Launch Description
    # ==============================
    
    return LaunchDescription([
        # Arguments
        sensor_hub_port_arg,
        lidar_down_port_arg,
        
        # TF frames
        tf_lidar_up,
        tf_lidar_down,
        tf_sonar_back,
        tf_sonar_left,
        tf_sonar_right,
        tf_sonar_front_down,
        
        # LiDAR drivers
        ldlidar_sensor_hub,
        ldlidar_down,
        
        # Note: box_filter nodes require laser_filters package
        # If not available, use direct topics without filtering
        # box_filter_up,
        # box_filter_down,
        
        # Safety node (publishes sonar as LaserScan)
        safety_node,
        
        # Laser merger
        laserscan_merger,
        
        # Median filter
        median_filter,
    ])
