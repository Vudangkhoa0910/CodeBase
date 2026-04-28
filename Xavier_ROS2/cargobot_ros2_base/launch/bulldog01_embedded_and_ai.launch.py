#!/usr/bin/env python3
"""
Bulldog01 Full Production Launch — Embedded + AI Lane Following

Pipeline:
  Sensors → Safety → Robot Management → AI (behaviour_cloning_ros2)
  AI đọc RTSP camera trực tiếp, publish /lane_follow_cmd
  MotionControl (C++) subscribe /lane_follow_cmd → /cmd_vel → x_scout
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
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
    ai_rate_arg = DeclareLaunchArgument(
        'ai_rate',
        default_value='30',
        description='AI timer rate Hz (CUDA Graph ~21ms → ~47 FPS GPU-bound; 30 target w/ system load)'
    )
    angular_offset_arg = DeclareLaunchArgument(
        'angular_offset',
        default_value='0.002',
        description='Steering angle offset correction (rad)'
    )
    ai_delay_arg = DeclareLaunchArgument(
        'ai_delay',
        default_value='8.0',
        description='Seconds delay before AI node starts (waits for base nodes to be ready)'
    )

    # =========================================================================
    # Create Launch Description
    # =========================================================================
    ld = LaunchDescription()
    ld.add_action(robot_name_arg)
    ld.add_action(ai_rate_arg)
    ld.add_action(angular_offset_arg)
    ld.add_action(ai_delay_arg)
    
    # =========================================================================
    # 1. Scout Driver (x_scout) - Base movement
    # =========================================================================
    print("[LAUNCH] Starting x_scout driver...")
    x_scout_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('x_scout'),
            '/launch/x_scout.launch.py'
        ])
    )
    ld.add_action(x_scout_launch)
    
    # =========================================================================
    # 2. IMU (TL720D via CAN bus)
    # =========================================================================
    print("[LAUNCH] Starting IMU TL720D driver...")
    imu_tl720d_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('imu_tl720d'),
            '/launch/imu_tl720d.launch.py'
        ])
    )
    ld.add_action(imu_tl720d_launch)
    
    # =========================================================================
    # 3. GPS (Ublox)
    # =========================================================================
    print("[LAUNCH] Starting GPS driver...")
    ublox_gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('ublox_gps'),
            '/launch/ublox_gps_node-launch.py'
        ])
    )
    ld.add_action(ublox_gps_launch)
    
    # =========================================================================
    # 4. LiDAR (LD19) - Peripheral sensors
    # =========================================================================
    print("[LAUNCH] Starting LiDAR drivers...")
    safety_peripheral_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('safety'),
            '/launch/peripheral.launch.py'
        ])
    )
    ld.add_action(safety_peripheral_launch)
    
    # =========================================================================
    # 5. Robot Description (URDF/TF)
    # =========================================================================
    print("[LAUNCH] Starting robot description...")
    cargobot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('cargobot_description'),
            '/launch/load_robot_description.launch.py'
        ])
    )
    ld.add_action(cargobot_description_launch)
    
    # =========================================================================
    # 6. Sensor Fusion (EKF with GPS toggle)
    # =========================================================================
    print("[LAUNCH] Starting sensor fusion...")
    sensor_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('sensor_fusion'),
            '/launch/sensor_fusion_toggle_gps_launch.py'
        ])
    )
    ld.add_action(sensor_fusion_launch)
    
    # =========================================================================
    # 7. Safety System
    # =========================================================================
    print("[LAUNCH] Starting safety system...")
    
    # Laser scan multi merger
    laserscan_merger_node = Node(
        package='safety',
        executable='laserscan_multi_merger.py',
        name='laserscan_multi_merger',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(laserscan_merger_node)
    
    # Laser filtered median filter
    laser_filtered_medfilt_node = Node(
        package='safety',
        executable='laser_filtered_medfilt.py',
        name='laser_filtered_medfilt',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(laser_filtered_medfilt_node)
    
    # Safety node
    safety_node = Node(
        package='safety',
        executable='safety_bulldog01_ros2.py',
        name='safety',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(safety_node)
    
    # =========================================================================
    # 8. Robot Management - Core state machines
    # =========================================================================
    print("[LAUNCH] Starting robot management...")
    
    # Robot Status
    robot_status_node = Node(
        package='robot_management',
        executable='robot_status',
        name='robot_status',
        respawn=True,
        prefix=_MW_PREFIX,
        parameters=[
            {'robot_name': LaunchConfiguration('robot_name')},
            {'version_name': 'embedded_test'}
        ]
    )
    ld.add_action(robot_status_node)
    
    # Drive Source Manager (for supervisor override and advanced control)
    # DSM is kept for /drive_source_state but legacy topic disabled
    drive_source_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('drive_source_manager'),
            '/launch/dsm.launch.py'
        ])
    )
    ld.add_action(drive_source_manager_launch)
    
    # Drive Mode Manager - Main drive mode state machine (RC/TELE/AP/JOYSTICK)
    # This is the original ROS1 drive_mode_manager ported to ROS2
    drive_mode_manager_node = Node(
        package='robot_management',
        executable='drive_mode_manager',
        name='drive_mode_manager',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(drive_mode_manager_node)
    
    # Motion Control
    motion_control_node = Node(
        package='robot_management',
        executable='motion_control',
        name='MotionControl',
        respawn=True,
        prefix=_MW_PREFIX
    )
    ld.add_action(motion_control_node)
    
    # Operation Mode Manager - Controls operation modes (Deactivate/Cruise/Delivery)
    operation_mode_manager_node = Node(
        package='robot_management',
        executable='operation_mode_manager',
        name='operation_mode_manager',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(operation_mode_manager_node)
    
    # Delivery State Manager - Manages delivery workflow states
    delivery_state_manager_node = Node(
        package='robot_management',
        executable='delivery_state_manager',
        name='delivery_state_manager',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(delivery_state_manager_node)
    
    # Cruise State Manager - Manages cruise mode states
    cruise_state_manager_node = Node(
        package='robot_management',
        executable='cruise_state_manager',
        name='cruise_state_manager',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(cruise_state_manager_node)
    
    # =========================================================================
    # 9. Remote Control (for manual testing)
    # =========================================================================
    print("[LAUNCH] Starting remote control...")
    remote_control_node = Node(
        package='remote_control',
        executable='remote_control_node_bulldog01',
        name='remote_control_node',
        respawn=True,
        output='screen',
        prefix=_EMB_PREFIX
    )
    ld.add_action(remote_control_node)
    
    # =========================================================================
    # 10. MQTT Bridge (for server communication)
    # =========================================================================
    print("[LAUNCH] Starting MQTT bridge...")
    mqtt_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('mqtt_bridge'),
            '/launch/mqtt_bulldog.launch.py'
        ])
    )
    ld.add_action(mqtt_bridge_launch)
    
    # =========================================================================
    # 11. Route Planning
    # =========================================================================
    # Route Planner V2 - Converts server_cmd to global_path_gps
    print("[LAUNCH] Starting route_planner_v2...")
    route_planner_node = Node(
        package='route_planning',
        executable='route_planner_v2.py',
        name='route_planner_v2',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(route_planner_node)
    
    # Routed Map Publisher - Creates visualization from global_path_gps
    print("[LAUNCH] Starting routed_map_publisher...")
    routed_map_node = Node(
        package='route_planning',
        executable='routed_map_publisher.py',
        name='routed_map_publisher',
        respawn=True,
        output='screen',
        prefix=_MW_PREFIX
    )
    ld.add_action(routed_map_node)
    
    # =========================================================================
    # 12. Pi Bridge — TCP bridge Pi ROS1 ↔ Xavier ROS2
    # Pi (192.169.2.1) giữ nguyên ROS1, bridge qua TCP:9191
    # =========================================================================
    print("[LAUNCH] Starting Pi bridge (ROS1 ↔ ROS2 TCP)...")
    pi_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('pi_bridge'),
            '/launch/pi_bridge.launch.py'
        ])
    )
    ld.add_action(pi_bridge_launch)

    # =========================================================================
    # 13. Camera Reader — DISABLED for production (CPU optimization)
    #     Opens 4 RTSP streams (front/left/right/back), each with always-on
    #     decode thread. In ROS1, Xavier only ran gscam (1 front camera);
    #     left/right/back were on the Pi. AI node reads RTSP directly,
    #     so camera_reader is only needed for logging/debug visualization.
    #
    #     CPU impact: 4 RTSP decode threads + 1 duplicate front = ~5 streams
    #     vs ROS1's 1 stream. Disabling saves ~20-30% total CPU on ARM.
    #
    #     To re-enable for logging/debug:
    #       Uncomment the lines below, or launch camera_reader_node separately.
    # =========================================================================
    # print("[LAUNCH] Starting camera reader node...")
    # camera_reader_node = Node(
    #     package='behaviour_cloning_ros2',
    #     executable='camera_reader_node.py',
    #     name='camera_reader',
    #     respawn=True,
    #     output='screen',
    #     prefix=_MW_PREFIX,
    # )
    # ld.add_action(camera_reader_node)

    # =========================================================================
    # 14. AI Lane Following — behaviour_cloning_ros2 (PRODUCTION)
    #
    #     Pipeline:
    #       RTSP camera → ONNX (CUDA) → /lane_follow_cmd (LaneFollowing)
    #       → MotionControl C++ → /cmd_vel → x_scout driver → robot wheels
    #
    #     Flags production:
    #       debug=false             : velocity thật, không zero
    #       disable_stuck_detection=false : lidar stuck recovery ACTIVE
    #
    #     Delayed 8s: chờ drive_state, motion_stt, safety, route nodes ready
    # =========================================================================
    print("[LAUNCH] Scheduling AI lane follower (8s delayed start)...")

    # --- AI WITH MAP (comment out when using no-map mode) ---
    # ai_model_test_bgr_rtsp.py: GPU preprocessing (PyCUDA) + NVDEC hardware decode
    # Uses routed_map from route_planner for navigation at intersections.
    # → ~60% less CPU vs ai_model_test_bgr.py (CPU-only preprocessing + software decode)
    # ai_node = Node(
    #     package='behaviour_cloning_ros2',
    #     executable='ai_model_test_bgr_rtsp.py',
    #     name='lane_follower',
    #     respawn=True,
    #     output='screen',
    #     prefix=_AI_PREFIX,
    #     parameters=[{
    #         'debug': False,
    #         'disable_stuck_detection': False,
    #         'ai_rate': LaunchConfiguration('ai_rate'),
    #         'angular_offset': LaunchConfiguration('angular_offset'),
    #     }]
    # )

    # --- AI NO-MAP (active) ---
    # ai_model_test_bgr_rtsp_nomap.py: Same as above but uses go_straight.jpg
    # as default map. AI drives on camera alone — no routed_map needed.
    # Matches ROS1 no-map behavior.
    ai_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_test_bgr_rtsp_nomap.py',
        name='lane_follower',
        respawn=True,
        output='screen',
        prefix=_AI_PREFIX,
        parameters=[{
            'debug': False,
            'disable_stuck_detection': False,
            'ai_rate': LaunchConfiguration('ai_rate'),
            'angular_offset': LaunchConfiguration('angular_offset'),
        }]
    )

    delayed_ai = TimerAction(
        period=LaunchConfiguration('ai_delay'),
        actions=[ai_node]
    )
    ld.add_action(delayed_ai)

    print("[LAUNCH] Bulldog01 Embedded + AI System Ready!")
    return ld