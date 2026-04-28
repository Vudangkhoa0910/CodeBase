#!/usr/bin/env python3
"""
Launch file for AI Model Test BGR RTSP node (PA1).

PA1: đọc RTSP trực tiếp từ direct camera IPs trong node AI luôn,
     KHÔNG qua camera_reader_node — không có bước CompressedImage JPEG encode/decode.
     Log: RTSP: X.XHz | Inf_FPS: X.X | Inf: Xms (2 FPS riêng biệt)

So sánh với PA2 (ai_model_test_bgr.launch.py):
  PA2: camera_reader_node → JPEG encode → /compressed topic → imdecode → inference
  PA1: CameraStream (RTSP) → ndarray BGR → resize → inference  (~3-5ms ít hơn)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('behaviour_cloning_ros2')

    default_model_path = os.path.join(
        pkg_dir, 'models',
        'bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx'
    )

    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value=default_model_path,
        description='Path to the ONNX model file'
    )

    ai_rate_arg = DeclareLaunchArgument(
        'ai_rate',
        default_value='30',
        description='AI inference rate in Hz'
    )

    angular_offset_arg = DeclareLaunchArgument(
        'angular_offset',
        default_value='0.002',
        description='Angular offset for steering correction'
    )

    debug_arg = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Enable debug mode'
    )

    # PA1: AI node kết nối RTSP trực tiếp — không cần camera_reader_node
    ai_model_rtsp_node = Node(
        package='behaviour_cloning_ros2',
        executable='ai_model_test_bgr_rtsp.py',
        name='ai_model_test_bgr_rtsp_node',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'ai_rate':    LaunchConfiguration('ai_rate'),
            'angular_offset': LaunchConfiguration('angular_offset'),
            'debug':      LaunchConfiguration('debug'),
        }],
    )

    return LaunchDescription([
        model_path_arg,
        ai_rate_arg,
        angular_offset_arg,
        debug_arg,
        ai_model_rtsp_node,
    ])
