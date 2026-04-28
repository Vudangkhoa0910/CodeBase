"""
ROS2 Launch file for AI Model No Map Node.

This launch file starts the AI model for lane following without map input (Bulldog01).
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
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value=os.path.join(pkg_dir, 'models', 'bulldog_sumtn_adaptive_full_demo_ocp3_v1_v24_256_e59_a100_bgr.onnx'),
        description='Path to the ONNX model file'
    )
    
    ai_rate_arg = DeclareLaunchArgument(
        'ai_rate',
        default_value='40',
        description='AI processing rate in Hz'
    )
    
    angular_offset_arg = DeclareLaunchArgument(
        'angular_offset',
        default_value='-0.001',
        description='Angular steering offset'
    )
    
    debug_arg = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Enable debug mode'
    )
    
    # AI Model No Map Node
    ai_model_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_no_map.py',
        name='ai_model_no_map',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'ai_rate': LaunchConfiguration('ai_rate'),
            'angular_offset': LaunchConfiguration('angular_offset'),
            'debug': LaunchConfiguration('debug'),
        }],
        respawn=True,
        respawn_delay=2.0,
    )
    
    return LaunchDescription([
        # Environment variables for CUDA
        SetEnvironmentVariable('CUDA_VISIBLE_DEVICES', '0'),
        
        # Launch arguments
        model_path_arg,
        ai_rate_arg,
        angular_offset_arg,
        debug_arg,
        
        # Nodes
        ai_model_node,
    ])
