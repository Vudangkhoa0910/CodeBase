"""
ROS2 Launch file for Unified AI Model Node.

This launch file starts the unified AI model supporting multiple model types.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('behaviour_cloning_ros2')
    
    # Declare launch arguments
    model_type_arg = DeclareLaunchArgument(
        'model_type',
        default_value='standard',
        description='Model type: standard, no_map, multi_cam, multi_cam_bgr, high_cmd'
    )
    
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Path to the ONNX model file (empty to use default from config)'
    )
    
    total_camera_arg = DeclareLaunchArgument(
        'total_camera',
        default_value='1',
        description='Number of cameras (1 for single, 3-4 for multi-cam)'
    )
    
    ai_rate_arg = DeclareLaunchArgument(
        'ai_rate',
        default_value='40',
        description='AI processing rate in Hz'
    )
    
    angular_offset_arg = DeclareLaunchArgument(
        'angular_offset',
        default_value='0.005',
        description='Angular steering offset'
    )
    
    # Unified AI Model Node
    ai_model_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_unified.py',
        name='unified_ai_model',
        output='screen',
        parameters=[{
            'model_type': LaunchConfiguration('model_type'),
            'model_path': LaunchConfiguration('model_path'),
            'total_camera': LaunchConfiguration('total_camera'),
            'ai_rate': LaunchConfiguration('ai_rate'),
            'angular_offset': LaunchConfiguration('angular_offset'),
        }],
        respawn=True,
        respawn_delay=2.0,
    )
    
    return LaunchDescription([
        # Environment variables
        SetEnvironmentVariable('CUDA_VISIBLE_DEVICES', '0'),
        
        # Launch arguments
        model_type_arg,
        model_path_arg,
        total_camera_arg,
        ai_rate_arg,
        angular_offset_arg,
        
        # Nodes
        ai_model_node,
    ])
