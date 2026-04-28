#!/usr/bin/env python3
"""
Bulldog01 Full System Launch - ROS2
Equivalent to bulldog_delivery.launch from ROS1

This launch file starts all nodes required for Bulldog01 robot operation:
- Scout driver (x_scout)
- Sensors (IMU, GPS, LiDAR, Camera)
- AI Lane Following
- Safety system
- Robot management
- Route planning
- MQTT bridge
- Sensor fusion
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# =============================================================================
# CPU Affinity Configuration for Jetson Xavier NX (6 cores: 0-5)
# Matches behaviour_cloning_ros2/resource_manager.py core layout
# =============================================================================
_TOTAL_CORES = os.cpu_count() or 6
if _TOTAL_CORES >= 8:
    _EMB_PREFIX = 'taskset -c 0,1'
    _MW_PREFIX  = 'taskset -c 2,3'
    _AI_PREFIX  = 'taskset -c 4,5,6,7'
elif _TOTAL_CORES >= 6:
    _EMB_PREFIX = 'taskset -c 0,1'
    _MW_PREFIX  = 'taskset -c 2,3'
    _AI_PREFIX  = 'taskset -c 4,5'
else:
    _EMB_PREFIX = ''
    _MW_PREFIX  = ''
    _AI_PREFIX  = ''


def generate_launch_description():
    
    # =========================================================================
    # Launch Arguments
    # =========================================================================
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='bulldog01_5f899b_ros2',
        description='Robot name for identification'
    )
    
    version_arg = DeclareLaunchArgument(
        'version_name',
        default_value='v3',
        description='Software version'
    )
    
    enable_ai_arg = DeclareLaunchArgument(
        'enable_ai',
        default_value='true',
        description='Enable AI lane following'
    )
    
    # =========================================================================
    # Create Launch Description
    # =========================================================================
    ld = LaunchDescription()
    
    # Add arguments
    ld.add_action(robot_name_arg)
    ld.add_action(version_arg)
    ld.add_action(enable_ai_arg)
    
    # =========================================================================
    # 1. Scout Driver (x_scout)
    # =========================================================================
    x_scout_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('x_scout'),
            '/launch/x_scout.launch.py'
        ])
    )
    ld.add_action(x_scout_launch)
    
    # =========================================================================
    # 2. Remote Control
    # =========================================================================
    remote_control_node = Node(
        package='remote_control',
        executable='remote_control_node_bulldog01',
        name='remote_control_node',
        respawn=True,
        output='log',
        prefix=_EMB_PREFIX
    )
    ld.add_action(remote_control_node)
    
    # =========================================================================
    # 3. Sensors
    # =========================================================================
    
    # 3.1 IMU (TL720D via CAN bus)
    imu_tl720d_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('imu_tl720d'),
            '/launch/imu_tl720d.launch.py'
        ])
    )
    ld.add_action(imu_tl720d_launch)
    
    # 3.2 GPS (Ublox)
    ublox_gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ublox_gps'),
            '/launch/ublox_gps_node-launch.py'
        ])
    )
    ld.add_action(ublox_gps_launch)
    
    # 3.3 NTRIP Client (RTK correction)
    ntrip_client_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ntrip_client'),
            '/launch/ntrip_client_asimov_launch.py'
        ])
    )
    ld.add_action(ntrip_client_launch)
    
    # 3.4 LiDAR (LD19) - Peripheral sensors
    safety_peripheral_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('safety'),
            '/launch/peripheral.launch.py'
        ])
    )
    ld.add_action(safety_peripheral_launch)
    
    # =========================================================================
    # 4. Robot Description (URDF/TF)
    # =========================================================================
    cargobot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('cargobot_description'),
            '/launch/load_robot_description.launch.py'
        ])
    )
    ld.add_action(cargobot_description_launch)
    
    # =========================================================================
    # 5. Sensor Fusion (with GPS Toggle - Port from ROS1 bulldog01)
    # =========================================================================
    sensor_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('sensor_fusion'),
            '/launch/sensor_fusion_toggle_gps_launch.py'
        ])
    )
    ld.add_action(sensor_fusion_launch)
    
    # =========================================================================
    # 6. Safety System
    # =========================================================================
    
    # 6.1 Laser scan multi merger (replaces ira_laser_tools)
    laserscan_merger_node = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(laserscan_merger_node)
    
    # 6.2 Laser filtered median filter
    laser_filtered_medfilt_node = Node(
        package='safety',
        executable='laser_filtered_medfilt.py',
        name='laser_filtered_medfilt',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(laser_filtered_medfilt_node)
    
    # 6.3 Safety node
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01_ros2.py',
        name='safety',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(safety_node)
    
    # =========================================================================
    # 7. Robot Management Nodes
    # =========================================================================
    
    # 7.1 Operation Mode Manager
    operation_mode_manager_node = Node(
        package='robot_management',
        executable='operation_mode_manager',
        name='OperationModeManager',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(operation_mode_manager_node)
    
    # 7.2 Drive Mode Manager (or DSM)
    drive_mode_manager_node = Node(
        package='robot_management',
        executable='drive_mode_manager',
        name='DriveModeManager',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(drive_mode_manager_node)
    
    # 7.3 Autopilot Manager
    autopilot_manager_node = Node(
        package='robot_management',
        executable='autopilot_manager',
        name='AutopilotManager',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(autopilot_manager_node)
    
    # 7.4 Cruise State Manager
    cruise_state_manager_node = Node(
        package='robot_management',
        executable='cruise_state_manager',
        name='CruiseStateManager',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(cruise_state_manager_node)
    
    # 7.5 Delivery State Manager
    delivery_state_manager_node = Node(
        package='robot_management',
        executable='delivery_state_manager',
        name='DeliveryStateManager',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(delivery_state_manager_node)
    
    # 7.6 Motion Control
    motion_control_node = Node(
        package='robot_management',
        executable='motion_control',
        name='MotionControl',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(motion_control_node)
    
    # 7.7 Robot Status
    robot_status_node = Node(
        package='robot_management',
        executable='robot_status',
        name='robot_status',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX,
        parameters=[
            {'robot_name': LaunchConfiguration('robot_name')},
            {'version_name': LaunchConfiguration('version_name')}
        ]
    )
    ld.add_action(robot_status_node)
    
    # =========================================================================
    # 8. Route Planning
    # =========================================================================
    route_planner_node = Node(
        package='route_planning',
        executable='route_planner_v2.py',
        name='route_planner',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(route_planner_node)
    
    routed_map_node = Node(
        package='route_planning',
        executable='routed_map_publisher.py',
        name='routed_map_publisher',
        respawn=True,
        output='log',
        prefix=_MW_PREFIX
    )
    ld.add_action(routed_map_node)
    
    # =========================================================================
    # 9. MQTT Bridge (Server connection)
    # =========================================================================
    mqtt_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('mqtt_bridge'),
            '/launch/mqtt_bulldog.launch.py'
        ])
    )
    ld.add_action(mqtt_bridge_launch)
    
    # =========================================================================
    # 10. Logs
    # =========================================================================
    logs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('logs'),
            '/launch/logs.launch.py'
        ])
    )
    ld.add_action(logs_launch)
    
    # =========================================================================
    # 11. AI Lane Following (with delay to ensure other nodes are ready)
    #     Controlled by enable_ai:=true|false. Set false when running AI
    #     separately via ./ai.sh (RTSP variant) to avoid duplicate inference.
    # =========================================================================
    ai_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_test_bgr.py',
        name='lane_follower',
        respawn=True,
        output='log',
        prefix=_AI_PREFIX,
        condition=IfCondition(LaunchConfiguration('enable_ai'))
    )
    # Delay AI start by 5 seconds
    delayed_ai_node = TimerAction(
        period=5.0,
        actions=[ai_node]
    )
    ld.add_action(delayed_ai_node)
    
    return ld
