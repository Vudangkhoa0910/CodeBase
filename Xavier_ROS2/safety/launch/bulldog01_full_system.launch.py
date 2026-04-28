#!/usr/bin/env python3
"""
Bulldog01 Complete System Launch - ROS2

Launch toàn bộ hệ thống robot Bulldog01 ROS2 - PORT CHÍNH XÁC TỪ ROS1

Architecture:
==============
1. Safety System:
   - ldlidar_stl_ros2 (SENSOR_HUB @ 1Mbps) → /scan/lidar2d/up + /sonar/*
   - laserscan_multi_merger → /scan_multi
   - laser_filtered_medfilt → /filtered/laser_scan/topic
   - safety_bulldog01_ros2 → /safety_limit_speed

2. Motor Control:
   - x_scout → /odom, /cmd_vel

3. Remote Control:
   - remote_control_node_scout → /joystick_control

4. Robot Management (optional):
   - robot_management → /drive_state, /motion_control

Hardware Requirements:
=====================
- /dev/ttySENSOR_HUB @ 1Mbps (LiDAR LD19 + 4 Sonar sensors)
- /dev/ttySCOUT @ 115200 (X-Scout motor controller)
- Joystick/Gamepad (optional)

Usage:
======
  # Full system
  ros2 launch safety bulldog01_full_system.launch.py

  # Custom ports
  ros2 launch safety bulldog01_full_system.launch.py sensor_hub_port:=/dev/ttyUSB0 scout_port:=/dev/ttyUSB1

  # Without robot_management
  ros2 launch safety bulldog01_full_system.launch.py enable_robot_management:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ==============================
    # Environment Variables
    # ==============================
    
    # Disable FastRTPS shared memory (fix for Docker)
    env_fastrtps = SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', '')
    env_qos = SetEnvironmentVariable('RMW_FASTRTPS_USE_QOS_FROM_XML', '0')
    
    # ==============================
    # Launch Arguments
    # ==============================
    
    sensor_hub_port_arg = DeclareLaunchArgument(
        'sensor_hub_port',
        default_value='/dev/ttySENSOR_HUB',
        description='Serial port for SENSOR_HUB (LiDAR + Sonar) @ 1Mbps'
    )
    
    scout_port_arg = DeclareLaunchArgument(
        'scout_port',
        default_value='/dev/ttySCOUT',
        description='Serial port for X-Scout motor controller @ 115200'
    )
    
    enable_robot_management_arg = DeclareLaunchArgument(
        'enable_robot_management',
        default_value='false',
        description='Enable robot management node'
    )
    
    enable_remote_control_arg = DeclareLaunchArgument(
        'enable_remote_control',
        default_value='true',
        description='Enable remote control node'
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
    # args: x y z yaw pitch roll parent_frame child_frame
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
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
    # 1. LiDAR + Sonar Driver (SENSOR_HUB)
    # ==============================
    
    ldlidar_sensor_hub = Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='lidar_front_up_demo',  # Giữ tên như ROS1
        output='screen',
        respawn=True,
        parameters=[
            {'product_name': 'LDLiDAR_LD19'},
            {'topic_name': 'scan/lidar2d/up'},
            {'frame_id': 'base_laser'},
            {'port_name': LaunchConfiguration('sensor_hub_port')},
            {'port_baudrate': 1000000},
            {'sensor_number': 4},
            {'laser_scan_dir': False},  # Clockwise (như ROS1)
            {'enable_angle_crop_func': True},
            {'angle_crop_min': 180.0},
            {'angle_crop_max': 360.0},
            {'enable_sonar': True},
            {'sonar_frame_back': 'sonar_back_link'},
            {'sonar_frame_left': 'sonar_left_link'},
            {'sonar_frame_right': 'sonar_right_link'},
            {'sonar_frame_front_down': 'sonar_front_down_link'},
        ]
    )
    
    # ==============================
    # 2. Safety Pipeline
    # ==============================
    
    # Laser scan merger (thay thế ira_laser_tools)
    laserscan_merger = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        output='screen',
        parameters=[{
            'destination_frame': 'base_link',
            'scan_destination_topic': '/scan_multi',
            'cloud_destination_topic': '/merged_cloud',
            'laserscan_topics': '/scan/lidar2d/up /laser_scan/back /laser_scan/sonar_left /laser_scan/sonar_right /laser_scan/front_sonar_down',
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0175,
            'scan_time': 0.0333,
            'range_min': 0.10,
            'range_max': 10.0,
        }]
    )
    
    # Median filter
    median_filter = Node(
        package='safety',
        executable='laser_filtered_medfilt.py',
        name='laser_scan_median_filter_node',
        output='screen',
        parameters=[{
            'input_topic': '/scan_multi',
            'output_topic': '/filtered/laser_scan/topic',
            'kernel_size': 5,
        }]
    )
    
    # Safety node
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01_ros2.py',
        name='safety',
        output='screen',
    )
    
    # ==============================
    # 3. Motor Control (X-Scout)
    # ==============================
    
    x_scout_node = Node(
        package='x_scout',
        executable='x_scout_node',
        name='x_scout',
        output='screen',
        respawn=True,
        parameters=[{
            'port': LaunchConfiguration('scout_port'),
            'baudrate': 115200
        }]
    )
    
    # ==============================
    # 4. Remote Control (Bulldog01 specific channel mappings)
    # ==============================
    
    remote_control_node = Node(
        package='remote_control',
        executable='remote_control_node_bulldog01',  # Bulldog01-specific channel mappings
        name='remote_control_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_remote_control'))
    )
    
    # ==============================
    # 5. Robot Management (optional)
    # ==============================
    
    # robot_management_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('robot_management'),
    #             'launch',
    #             'robot_manager.launch.py'
    #         ])
    #     ]),
    #     condition=IfCondition(LaunchConfiguration('enable_robot_management'))
    # )
    
    # ==============================
    # Launch Description
    # ==============================
    
    return LaunchDescription([
        # Environment
        env_fastrtps,
        env_qos,
        
        # Arguments
        sensor_hub_port_arg,
        scout_port_arg,
        enable_robot_management_arg,
        enable_remote_control_arg,
        enable_rviz_arg,
        
        # TF frames
        tf_base_to_laser,
        tf_sonar_back,
        tf_sonar_left,
        tf_sonar_right,
        tf_sonar_front_down,
        
        # LiDAR + Sonar
        ldlidar_sensor_hub,
        
        # Safety pipeline
        laserscan_merger,
        median_filter,
        safety_node,
        
        # Motor control
        x_scout_node,
        
        # Remote control
        remote_control_node,
    ])
