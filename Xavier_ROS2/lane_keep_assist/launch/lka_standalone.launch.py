"""
lka_standalone.launch.py — Lateral servo + fusion only (NO SUMTN AI).

Use this when SUMTN AI is launched separately elsewhere. You MUST remap its
output so fusion can subscribe to it:

    ros2 run behaviour_cloning_ros2 ai_model_test_bgr_rtsp_nomap.py \
        --ros-args -r /lane_follow_cmd:=/lane_follow_cmd_raw

For all-in-one deployment on Bulldog04 use `lka_with_ai.launch.py` instead.

Topology:
    SUMTN AI (external)    → /lane_follow_cmd_raw  (via remap)
    lateral_servo_node     → /lateral_servo_correction
    lka_fusion_node        → /lane_follow_cmd  (final fused output)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("lane_keep_assist")
    default_params = os.path.join(pkg_share, "config", "lka_params.yaml")

    params_file = LaunchConfiguration("params_file")
    enable_lka  = LaunchConfiguration("enable_lka")
    debug       = LaunchConfiguration("debug_print")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("enable_lka",  default_value="true"),
        DeclareLaunchArgument("debug_print", default_value="false"),

        Node(
            package="lane_keep_assist",
            executable="lateral_servo_node.py",
            name="lateral_servo_node",
            output="screen",
            parameters=[params_file, {"debug_print": debug}],
        ),

        Node(
            package="lane_keep_assist",
            executable="lka_fusion_node.py",
            name="lka_fusion_node",
            output="screen",
            parameters=[
                params_file,
                {"enable_lka": enable_lka, "debug_print": debug},
            ],
        ),
    ])
