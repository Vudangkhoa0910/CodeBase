"""Full-stack simulation launch — fake SUMTN + fake servo + real fusion node.

Exercises the exact same ROS graph that runs on Bulldog04, but with scenario-
driven publishers instead of behaviour_cloning_ros2 + EgoLanesLite. Use this
for bring-up smoke tests and for verifying param YAML correctness before
wiring up the camera.

Usage (from install/setup.bash)::

    ros2 launch lane_keep_assist_sim lka_sim.launch.py scenario:=straight_right_edge_drift
    ros2 launch lane_keep_assist_sim lka_sim.launch.py scenario:=kill_switch_mute

Available scenarios are listed in ``lane_keep_assist/scenarios.py``.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("lane_keep_assist")
    params_file = os.path.join(pkg_share, "config", "lka_params.yaml")

    scenario = LaunchConfiguration("scenario")
    record_csv = LaunchConfiguration("record_csv")
    freeze_after = LaunchConfiguration("freeze_after")

    return LaunchDescription([
        DeclareLaunchArgument(
            "scenario", default_value="straight_right_edge_drift",
            description="Name of scenario from lane_keep_assist.scenarios.SCENARIOS",
        ),
        DeclareLaunchArgument(
            "record_csv", default_value="/tmp/lka_fusion_record.csv",
            description="Output path for FusionRecorder",
        ),
        DeclareLaunchArgument(
            "freeze_after", default_value="0.0",
            description="Emulate servo crash after N sim seconds (0 = disabled)",
        ),

        # Fake SUMTN — publishes /lane_follow_cmd_raw + /map_status + /lka_enable
        Node(
            package="lane_keep_assist_sim",
            executable="sumtn_publisher_sim.py",
            name="sumtn_publisher_sim",
            output="screen",
            parameters=[{"scenario": scenario, "hz": 30.0, "loop": True}],
        ),

        # Fake servo — publishes /lateral_servo_correction + /lateral_servo_status
        Node(
            package="lane_keep_assist_sim",
            executable="servo_publisher_sim.py",
            name="servo_publisher_sim",
            output="screen",
            parameters=[{
                "scenario": scenario,
                "hz": 30.0,
                "loop": True,
                "freeze_after": freeze_after,
            }],
        ),

        # Real fusion node under test — reads production params from YAML.
        Node(
            package="lane_keep_assist",
            executable="lka_fusion_node.py",
            name="lka_fusion_node",
            output="screen",
            parameters=[params_file, {"debug_print": True}],
        ),

        # Recorder — writes CSV trace for diffing against offline runner.
        Node(
            package="lane_keep_assist_sim",
            executable="fusion_recorder.py",
            name="fusion_recorder",
            output="screen",
            parameters=[{"output": record_csv}],
        ),
    ])
