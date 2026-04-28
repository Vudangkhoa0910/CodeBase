#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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
    
    # Create launch description and populate
    ld = LaunchDescription()
    
    # Add arguments
    ld.add_action(venv_arg)
    
    # Include launch files from other packages
    cargobot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('cargobot_description'),
            '/launch/load_robot_description.launch.py'
        ])
    )
    ld.add_action(cargobot_description_launch)
    
    # x_scout_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         get_package_share_directory('x_scout'),
    #         '/launch/x_scout.launch.py'
    #     ])
    # )
    # ld.add_action(x_scout_launch)
    
    ros_imu_bno08x_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ros2_imu_bno08x_pkg'),
            '/launch/ros2_imu_bno08x_launch.py'
        ])
    )
    ld.add_action(ros_imu_bno08x_launch)
    
    ublox_gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ublox_gps'),
            '/launch/ublox_gps_node-launch.py'
        ])
    )
    ld.add_action(ublox_gps_launch)
    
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
    
    sensor_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('sensor_fusion'),
            '/launch/sensor_fusion_launch.py'
        ])
    )
    ld.add_action(sensor_fusion_launch)
    
    mqtt_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('mqtt_bridge'),
            '/launch/mqtt_bulldog.launch.py'
        ])
    )
    ld.add_action(mqtt_bridge_launch)
    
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
    
    # Logs node - package not available
   # fake_log_node = Node(
   #     package='logs',
   #     executable='fake_log.py',
   #     name='fake_log',
   #     respawn=True
   # )
   # ld.add_action(fake_log_node)
       
    # Motion control node
    # motion_control_node = Node(
    #     package='robot_management',
    #     executable='motion_control',
    #     name='MotionControl',
    #     respawn=True
    # )
    # ld.add_action(motion_control_node)
    
    # safety_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         get_package_share_directory('safety'),
    #         '/launch/safety.launch.py'
    #     ])
    # )
    # ld.add_action(safety_launch)
    
    logs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('logs'),
            '/launch/logs.launch.py'
        ])
    )
    ld.add_action(logs_launch)
        
    return ld