#!/usr/bin/env python3
"""
Stable Launch File with Sequential Sensor Initialization
=========================================================

PROBLEM IDENTIFIED:
- When launching IMU, GPS, and X-Scout simultaneously, serial port conflicts occur
- Race conditions during initialization cause unstable behavior
- GPS node's OnProcessExit event handler can shutdown entire system

SOLUTION IMPLEMENTED:
1. Sequential initialization with TimerAction delays between sensor nodes
2. Priority order: IMU (fastest) -> GPS (medium) -> X-Scout (slowest)
3. Sensor Fusion launches AFTER all sensors are ready
4. 2-second delays between each sensor to ensure proper initialization

TIMING:
- t=0s: IMU starts
- t=2s: GPS starts  
- t=4s: X-Scout starts
- t=6s: Sensor Fusion starts (after all sensors initialized)
- t=6s+: All other nodes/launches start normally

This ensures stable operation when all components run together.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, 
    DeclareLaunchArgument,
    TimerAction,
    RegisterEventHandler
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node


def generate_launch_description():
    # Get the launch directory
    cargobot_dir = get_package_share_directory('cargobot_ros2_base')
    
    # Declare launch arguments
    venv_arg = DeclareLaunchArgument(
        'venv',
        default_value='/home/xavier/ai_venv/bin/python3',
        description='Python virtual environment path'
    )
    
    # Create launch description
    ld = LaunchDescription()
    
    # Add arguments
    ld.add_action(venv_arg)
    
    # ========================================================================
    # NON-SENSOR COMPONENTS (can start immediately - no serial port conflicts)
    # ========================================================================
    
    cargobot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('cargobot_description'),
            '/launch/load_robot_description.launch.py'
        ])
    )
    ld.add_action(cargobot_description_launch)
    
    ntrip_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ntrip_client'),
            '/launch/ntrip_client_launch.py'
        ])
    )
    ld.add_action(ntrip_client_launch)
    
    safety_peripheral_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('safety'),
            '/launch/peripheral.launch.py'
        ])
    )
    ld.add_action(safety_peripheral_launch)
    
    mqtt_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('mqtt_bridge'),
            '/launch/mqtt_bulldog.launch.py'
        ])
    )
    ld.add_action(mqtt_bridge_launch)
    
    logs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('logs'),
            '/launch/logs.launch.py'
        ])
    )
    ld.add_action(logs_launch)
    
    # ========================================================================
    # SEQUENTIAL SENSOR INITIALIZATION (Critical for stability!)
    # ========================================================================
    
    # STEP 1: IMU Launch (t=0s) - Fastest initialization
    ros_imu_bno08x_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ros2_imu_bno08x_pkg'),
            '/launch/ros2_imu_bno08x_launch.py'
        ])
    )
    ld.add_action(ros_imu_bno08x_launch)
    
    # STEP 2: GPS Launch (t=2s) - Medium initialization time
    ublox_gps_launch_delayed = TimerAction(
        period=2.0,  # Wait 2 seconds after IMU
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    get_package_share_directory('ublox_gps'),
                    '/launch/ublox_gps_node-launch.py'
                ])
            )
        ]
    )
    ld.add_action(ublox_gps_launch_delayed)
    
    # STEP 3: X-Scout Launch (t=4s) - Slower initialization
    x_scout_launch_delayed = TimerAction(
        period=4.0,  # Wait 4 seconds after IMU (2s after GPS)
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    get_package_share_directory('x_scout'),
                    '/launch/x_scout.launch.py'
                ])
            )
        ]
    )
    ld.add_action(x_scout_launch_delayed)
    
    # STEP 4: Sensor Fusion (t=6s) - AFTER all sensors are ready
    sensor_fusion_launch_delayed = TimerAction(
        period=6.0,  # Wait 6 seconds for all sensors to be ready
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    get_package_share_directory('sensor_fusion'),
                    '/launch/sensor_fusion_launch.py'
                ])
            )
        ]
    )
    ld.add_action(sensor_fusion_launch_delayed)
    
    # ========================================================================
    # CONTROL & MANAGEMENT NODES (can start anytime)
    # ========================================================================
    
    remote_control_node = Node(
        package='remote_control',
        executable='remote_control_node_bulldog01',
        name='remote_control_node',
        respawn=True
    )
    ld.add_action(remote_control_node)
    
    # Robot management nodes
    operation_mode_manager_node = Node(
        package='robot_management',
        executable='operation_mode_manager',
        name='OperationModeManager',
        respawn=True
    )
    ld.add_action(operation_mode_manager_node)
    
    drive_mode_manager_node = Node(
        package='robot_management',
        executable='drive_mode_manager',
        name='DriveModeManager',
        respawn=True
    )
    ld.add_action(drive_mode_manager_node)
    
    autopilot_manager_node = Node(
        package='robot_management',
        executable='autopilot_manager',
        name='AutopilotManager',
        respawn=True
    )
    ld.add_action(autopilot_manager_node)
    
    cruise_state_manager_node = Node(
        package='robot_management',
        executable='cruise_state_manager',
        name='CruiseStateManager',
        respawn=True
    )
    ld.add_action(cruise_state_manager_node)
    
    delivery_state_manager_node = Node(
        package='robot_management',
        executable='delivery_state_manager',
        name='DeliveryStateManager',
        respawn=True
    )
    ld.add_action(delivery_state_manager_node)
    
    robot_status_node = Node(
        package='robot_management',
        executable='robot_status',
        name='robot_status',
        respawn=True,
        parameters=[
            {'robot_name': 'bulldog01_5f899b'},
            {'version_name': 'v3'}
        ]
    )
    ld.add_action(robot_status_node)
    
    # Route planning nodes
    route_planner_node = Node(
        package='route_planning',
        executable='route_planner_v2.py',
        name='route_planner',
        respawn=True
    )
    ld.add_action(route_planner_node)
    
    routed_map_node = Node(
        package='route_planning',
        executable='routed_map_publisher.py',
        name='routed_map',
        respawn=True
    )
    ld.add_action(routed_map_node)
    
    return ld
