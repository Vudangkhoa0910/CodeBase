#!/usr/bin/env python3
"""
Launch file cho Diagnostic System (DEPRECATED)

⚠️ CẢNH BÁO: Launch file này đã DEPRECATED
   Safety Manager đã được tách thành package riêng 'safety_manager'
   
Sử dụng thay thế:
   1. ros2 launch safety diagnostic.launch.py        # Chỉ diagnostic
   2. ros2 launch safety_manager safety_manager.launch.py  # Chỉ safety manager
   
Hoặc khởi động cả hai trong 2 terminal riêng biệt.

File này được giữ lại chỉ để tương thích backward, sẽ bị xóa trong tương lai.
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import sys


def generate_launch_description():
    print("=" * 80)
    print("⚠️  WARNING: diagnostic_safety.launch.py is DEPRECATED")
    print("=" * 80)
    print("Safety Manager has been moved to separate package 'safety_manager'")
    print("")
    print("Please use instead:")
    print("  1. ros2 launch safety diagnostic.launch.py")
    print("  2. ros2 launch safety_manager safety_manager.launch.py")
    print("=" * 80)
    
    # Declare arguments
    update_rate_arg = DeclareLaunchArgument(
        'update_rate',
        default_value='1.0',
        description='Health status update rate (Hz)'
    )
    
    heartbeat_timeout_arg = DeclareLaunchArgument(
        'heartbeat_timeout',
        default_value='2.0',
        description='Module heartbeat timeout (seconds)'
    )
    
    # Diagnostic Node (from safety package)
    diagnostic_node = Node(
        package='safety',
        executable='diagnostic_node.py',
        name='diagnostic_node',
        output='screen',
        parameters=[{
            'update_rate': LaunchConfiguration('update_rate'),
            'heartbeat_timeout': LaunchConfiguration('heartbeat_timeout')
        }]
    )
    
    return LaunchDescription([
        update_rate_arg,
        heartbeat_timeout_arg,
        diagnostic_node
    ])
