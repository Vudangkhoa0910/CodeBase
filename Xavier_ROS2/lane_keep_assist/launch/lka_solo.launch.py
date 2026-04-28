"""
lka_solo.launch.py — lateral_servo_node ONLY, no AI, no fusion.

Purpose: validate the servo's detect→steer loop in isolation. Servo
publishes /lane_follow_cmd DIRECTLY with a constant forward speed.

    Topology:
        RTSP camera  →  lateral_servo_node  →  /lane_follow_cmd
                                                 (linear = linear_speed,
                                                  angular = P-controller dw)

Pre-conditions before launching:
  * SUMTN AI node MUST be stopped (both would publish /lane_follow_cmd).
  * lka_fusion_node MUST be stopped (it also publishes /lane_follow_cmd).
  * Downstream consumer (e.g. high_level_cmd_handler) must be alive so the
    robot actually drives from /lane_follow_cmd.

Usage:
    ros2 launch lane_keep_assist lka_solo.launch.py           # 3 km/h default
    ros2 launch lane_keep_assist lka_solo.launch.py linear_speed:=0.5
    ros2 launch lane_keep_assist lka_solo.launch.py debug_print:=true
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

    params_file   = LaunchConfiguration("params_file")
    linear_speed  = LaunchConfiguration("linear_speed")
    debug         = LaunchConfiguration("debug_print")
    camera_topic  = LaunchConfiguration("camera_topic")

    return LaunchDescription([
        DeclareLaunchArgument("params_file",  default_value=default_params),
        # 3 km/h = 0.833 m/s — conservative solo-test speed.
        DeclareLaunchArgument("linear_speed", default_value="0.833"),
        DeclareLaunchArgument("debug_print",  default_value="false"),
        # Empty camera_topic → servo opens RTSP directly (adds ~40% CPU for
        # HEVC decode but required when no AI node is republishing frames).
        DeclareLaunchArgument("camera_topic", default_value=""),

        Node(
            package="lane_keep_assist",
            executable="lateral_servo_node.py",
            name="lateral_servo_node",
            output="screen",
            parameters=[
                params_file,
                {
                    "publish_lane_follow": True,
                    "linear_speed":        linear_speed,
                    "camera_topic":        camera_topic,
                    "debug_print":         debug,
                },
            ],
        ),
    ])
