#!/usr/bin/env python3
"""
Complete Bulldog01 ROS2 System Launch

This is the main launch file for starting all components of the bulldog01 robot.
It matches the ROS1 bulldog01 system architecture exactly.

Components:
1. Safety System:
   - LiDAR drivers (SENSOR_HUB + LIDAR_DOWN)
   - Sonar sensors (via SENSOR_HUB)
   - Laser scan filtering and merging
   - Safety node
   
2. Base Driver:
   - x_scout motor controller
   
3. Remote Control:
   - RC input processing
   
4. Robot Management:
   - State machine
   - Motion control

Usage:
  ros2 launch safety bulldog01_bringup.launch.py
  
  # With custom ports:
  ros2 launch safety bulldog01_bringup.launch.py sensor_hub_port:=/dev/ttyUSB0 lidar_down_port:=/dev/ttyUSB1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ==============================
    # Declare Arguments
    # ==============================
    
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
    
    can_port_arg = DeclareLaunchArgument(
        'can_port',
        default_value='can0',
        description='CAN interface for x_scout motor controller'
    )
    
    enable_robot_management_arg = DeclareLaunchArgument(
        'enable_robot_management',
        default_value='true',
        description='Enable robot management node'
    )
    
    enable_remote_control_arg = DeclareLaunchArgument(
        'enable_remote_control',
        default_value='true',
        description='Enable remote control node'
    )
    
    # ==============================
    # LiDAR Drivers
    # ==============================
    
    # SENSOR_HUB: LiDAR up + 4 Sonar sensors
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
            {'port_baudrate': 1000000},
            {'laser_scan_dir': True},
            {'enable_angle_crop_func': False},
            {'enable_sonar': True},
            {'num_sensor': 4},
            {'sonar_frame_back': 'sonar_back_link'},
            {'sonar_frame_left': 'sonar_left_link'},
            {'sonar_frame_right': 'sonar_right_link'},
            {'sonar_frame_front_down': 'sonar_front_down_link'},
        ]
    )
    
    # LiDAR Down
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
    # Safety Pipeline
    # ==============================
    
    # Safety node (converts sonar Range to LaserScan, computes safety limits)
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01.py',
        name='safety_node',
        output='screen',
    )
    
    # Laser scan merger
    laserscan_merger = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        output='screen',
        parameters=[{
            'destination_frame': 'base_link',
            'scan_destination_topic': '/scan_multi',
            'cloud_destination_topic': '/merged_cloud',
            'laserscan_topics': '/scan/lidar2d/up /scan/lidar2d/down /laser_scan/back /laser_scan/sonar_left /laser_scan/sonar_right /laser_scan/front_sonar_down',
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0175,
            'scan_time': 0.0333,
            'range_min': 0.30,
            'range_max': 10.0,
        }]
    )
    
    # Median filter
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
    # Base Driver (x_scout)
    # ==============================
    
    x_scout_node = Node(
        package='x_scout',
        executable='x_scout_node',
        name='x_scout_node',
        output='screen',
        parameters=[{
            'can_interface': LaunchConfiguration('can_port'),
        }]
    )
    
    # ==============================
    # Remote Control
    # ==============================
    
    remote_control_node = Node(
        package='remote_control',
        executable='remote_control_node',
        name='remote_control_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_remote_control'))
    )
    
    # ==============================
    # Robot Management
    # ==============================
    
    # Note: Include robot_management launch if needed
    # robot_management_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('robot_management'),
    #             'launch',
    #             'robot_management.launch.py'
    #         ])
    #     ]),
    #     condition=IfCondition(LaunchConfiguration('enable_robot_management'))
    # )
    
    # ==============================
    # TF Static Transforms - COMBINED INTO SINGLE NODE (saves ~70% CPU)
    # ==============================
    
    # Combined static transform publisher - replaces 6 separate processes
    combined_static_tf = Node(
        package='safety',
        executable='combined_static_tf.py',
        name='combined_static_tf_publisher',
        output='screen'
    )
    
    # ==============================
    # Launch Description
    # ==============================
    
    return LaunchDescription([
        # Arguments
        sensor_hub_port_arg,
        lidar_down_port_arg,
        can_port_arg,
        enable_robot_management_arg,
        enable_remote_control_arg,
        
        # TF frames - SINGLE combined node
        combined_static_tf,
        
        # Sensors
        ldlidar_sensor_hub,
        ldlidar_down,
        
        # Safety pipeline
        safety_node,
        laserscan_merger,
        median_filter,
        
        # Base driver
        x_scout_node,
        
        # Remote control
        remote_control_node,
    ])
