"""
ROS2 Launch file for AI Model Multi-BGR Node.

This launch file starts the multi-camera BGR AI model for lane following.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('behaviour_cloning_ros2')
    
    # Declare launch arguments
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value=os.path.join(pkg_dir, 'models', 'bulldog_mumtn_3cam_v1_v0_256_e7_a100_bgr.onnx'),
        description='Path to the ONNX model file'
    )
    
    total_camera_arg = DeclareLaunchArgument(
        'total_camera',
        default_value='3',
        description='Number of cameras to use (3 or 4)'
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
    
    # AI Model Multi-BGR Node
    ai_model_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_multi_bgr.py',
        name='ai_model_multi_bgr',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'total_camera': LaunchConfiguration('total_camera'),
            'ai_rate': LaunchConfiguration('ai_rate'),
            'angular_offset': LaunchConfiguration('angular_offset'),
        }],
        respawn=True,
        respawn_delay=2.0,
    )
    
    return LaunchDescription([
        # Environment variables for CUDA
        SetEnvironmentVariable('CUDA_VISIBLE_DEVICES', '0'),
        
        # Launch arguments
        model_path_arg,
        total_camera_arg,
        ai_rate_arg,
        angular_offset_arg,
        
        # Nodes
        ai_model_node,
    ])
