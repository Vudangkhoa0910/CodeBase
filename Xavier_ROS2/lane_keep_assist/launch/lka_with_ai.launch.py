"""
lka_with_ai.launch.py — full LKA stack, including SUMTN AI.

Boots the whole correction-layer pipeline in one call:

    1. SUMTN AI (behaviour_cloning_ros2/ai_model_test_bgr_rtsp_nomap.py)
       with output remapped /lane_follow_cmd → /lane_follow_cmd_raw
    2. lateral_servo_node                       → /lateral_servo_correction
    3. lka_fusion_node (SUMTN_raw + correction) → /lane_follow_cmd  (FINAL)

This is the recommended deployment launch for Bulldog04.

Usage:
    ros2 launch lane_keep_assist lka_with_ai.launch.py
    ros2 launch lane_keep_assist lka_with_ai.launch.py enable_lka:=false   # bypass

Runtime kill-switch (correction goes to zero, SUMTN passes through):
    ros2 topic pub -1 /lka_enable std_msgs/msg/Bool '{data: false}'
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    pkg_share  = get_package_share_directory("lane_keep_assist")
    bc_share   = get_package_share_directory("behaviour_cloning_ros2")
    params_default = os.path.join(pkg_share, "config", "lka_params.yaml")
    sumtn_model_default = os.path.join(
        bc_share, "models",
        "bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx",
    )

    params_file   = LaunchConfiguration("params_file")
    enable_lka    = LaunchConfiguration("enable_lka")
    debug         = LaunchConfiguration("debug_print")
    sumtn_model   = LaunchConfiguration("sumtn_model_path")
    sumtn_rate    = LaunchConfiguration("sumtn_rate")
    sumtn_offset  = LaunchConfiguration("sumtn_angular_offset")

    return LaunchDescription([
        DeclareLaunchArgument("params_file",          default_value=params_default),
        DeclareLaunchArgument("enable_lka",           default_value="true"),
        DeclareLaunchArgument("debug_print",          default_value="false"),
        DeclareLaunchArgument("sumtn_model_path",     default_value=sumtn_model_default),
        DeclareLaunchArgument("sumtn_rate",           default_value="30"),
        DeclareLaunchArgument("sumtn_angular_offset", default_value="0.002"),

        # ── SUMTN AI with output remapped to raw channel ──────────────────────
        # Remap is applied ONLY to this node; everyone else still sees
        # /lane_follow_cmd as the final fused topic.
        GroupAction([
            SetRemap(src="/lane_follow_cmd", dst="/lane_follow_cmd_raw"),
            Node(
                package="behaviour_cloning_ros2",
                executable="ai_model_test_bgr_rtsp_nomap.py",
                name="ai_model_test_bgr_rtsp_nomap_node",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
                parameters=[{
                    "model_path":     sumtn_model,
                    "ai_rate":        sumtn_rate,
                    "angular_offset": sumtn_offset,
                    "debug":          debug,
                }],
            ),
        ]),

        # ── Lateral servo: publishes /lateral_servo_correction ────────────────
        Node(
            package="lane_keep_assist",
            executable="lateral_servo_node.py",
            name="lateral_servo_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[params_file, {"debug_print": debug}],
        ),

        # ── Fusion: raw_cmd + correction → /lane_follow_cmd ───────────────────
        Node(
            package="lane_keep_assist",
            executable="lka_fusion_node.py",
            name="lka_fusion_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                params_file,
                {"enable_lka": enable_lka, "debug_print": debug},
            ],
        ),
    ])
