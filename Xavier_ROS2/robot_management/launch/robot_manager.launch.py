#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Declare launch arguments
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='robot_sim',
        description='Name of the robot'
    )
    
    version_name_arg = DeclareLaunchArgument(
        'version_name', 
        default_value='v2.2',
        description='Version of the robot'
    )

    # Launch configurations
    robot_name = LaunchConfiguration('robot_name')
    version_name = LaunchConfiguration('version_name')

    # Node definitions
    operation_mode_manager = Node(
        package='robot_management',
        executable='operation_mode_manager',
        name='operation_mode_manager',
        output='screen'
    )

    cruise_state_manager = Node(
        package='robot_management',
        executable='cruise_state_manager',
        name='cruise_state_manager'
    )

    delivery_state_manager = Node(
        package='robot_management',
        executable='delivery_state_manager',
        name='delivery_state_manager'
    )

    drive_mode_manager = Node(
        package='robot_management',
        executable='drive_mode_manager',
        name='drive_mode_manager'
    )

    autopilot_manager = Node(
        package='robot_management',
        executable='autopilot_manager',
        name='autopilot_manager'
    )

    # DISABLED: In ROS1, motion_control is not launched. Safety node publishes /cmd_vel directly.
    # motion_control = Node(
    #     package='robot_management',
    #     executable='motion_control',
    #     name='motion_control'
    # )

    robot_status = Node(
        package='robot_management',
        executable='robot_status',
        name='robot_status',
        output='screen',
        parameters=[{
            'robot_name': robot_name,
            'version_name': version_name
        }]
    )

    return LaunchDescription([
        robot_name_arg,
        version_name_arg,
        operation_mode_manager,
        cruise_state_manager, 
        delivery_state_manager,
        drive_mode_manager,
        autopilot_manager,
        # motion_control,  # DISABLED: safety_directly publishes /cmd_vel (same as ROS1)
        robot_status
    ])