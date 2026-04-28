"""
lka_record.launch.py — LKA correction layer + rosbag2 recorder.

This launch starts ONLY the LKA-specific nodes (lateral_servo + fusion) and
a parallel ``ros2 bag record``. It assumes SUMTN is already being published
by the main AI launch (or is intentionally absent in benchmark scenarios).
It does NOT spawn a second SUMTN — that would double-run the AI model, waste
GPU/CPU, and fight the production instance for the /lane_follow_cmd topic.

Two modes, selected via ``shadow``:

    shadow:=false   (default) — live operation. Fusion applies correction
                                to the upstream /lane_follow_cmd_raw.
    shadow:=true              — benchmark mode. Forces ``enable_lka:=false``
                                so the fusion node passes SUMTN through
                                unchanged; still loads EgoLanesLite + runs
                                the full timer graph so CPU/GPU load is
                                representative.

Prerequisite for live mode: the main AI launch must remap SUMTN's output
from ``/lane_follow_cmd`` to ``/lane_follow_cmd_raw`` so fusion can consume
it and publish the final ``/lane_follow_cmd``. See ``lka_with_ai.launch.py``
for the reference wiring.

Usage (live, recording real drive)::

    ros2 launch lane_keep_assist lka_record.launch.py \\
        bag_out:=~/lka_bags/run_$(date +%Y%m%d_%H%M%S)

Usage (shadow benchmark, no AI stack required)::

    ros2 launch lane_keep_assist lka_record.launch.py shadow:=true \\
        bag_out:=~/lka_bags/bench_$(date +%Y%m%d_%H%M%S)

Default recorded topics cover everything ``bag_replay.py`` needs to
reconstruct the overlay offline. Override via ``record_topics`` (space-
separated) or set to ``--all`` to capture the whole graph (beware:
/image_raw at 360p30 is ~20 MB/s).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Topics sufficient for: offline overlay replay + fusion gate audit +
# SUMTN-vs-fused diff. /image_raw dominates bandwidth (~20 MB/s @ 360p30);
# everything else is negligible.
DEFAULT_TOPICS = [
    "/image_raw",
    "/image_raw/compressed",          # present if image_transport republishes
    "/lane_follow_cmd",               # fused output (what robot obeys)
    "/lane_follow_cmd_raw",           # SUMTN pre-fusion
    "/lateral_servo_cmd",             # standalone servo cmd (for debug)
    "/lateral_servo_correction",      # servo's angular correction
    "/lateral_servo_status",          # err_px / rows / target / det%
    "/lka_fusion_debug",              # per-0.5s human-readable summary
    "/lka_fusion_state",              # 12-float snapshot @ fusion hz
    "/map_status",                    # route planner high_cmd/service/width (5 Hz)
    "/lka_enable",                    # runtime kill-switch
    "/odom",                          # pose for trajectory overlay
    "/imu/data",                      # yaw-rate cross-check
    "/gps/fix",                       # geo-reference (if GPS running)
]


def _launch_setup(context, *args, **kwargs):
    params_file  = LaunchConfiguration("params_file").perform(context)
    shadow       = LaunchConfiguration("shadow").perform(context).lower() in ("1", "true", "yes")
    enable_lka   = "false" if shadow else LaunchConfiguration("enable_lka").perform(context)
    debug        = LaunchConfiguration("debug_print").perform(context)
    bag_out      = LaunchConfiguration("bag_out").perform(context)
    topics_arg   = LaunchConfiguration("record_topics").perform(context).strip()

    bag_out_expanded = os.path.expanduser(bag_out)
    os.makedirs(os.path.dirname(bag_out_expanded) or ".", exist_ok=True)

    record_cmd = ["ros2", "bag", "record", "-o", bag_out_expanded,
                  "--storage", "sqlite3"]
    if topics_arg in ("--all", "all"):
        record_cmd.append("--all")
    else:
        topics = topics_arg.split() if topics_arg else DEFAULT_TOPICS
        record_cmd += topics

    debug_flag = debug.lower() in ("1", "true", "yes")

    return [
        Node(
            package="lane_keep_assist",
            executable="lateral_servo_node.py",
            name="lateral_servo_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[params_file, {"debug_print": debug_flag}],
        ),

        Node(
            package="lane_keep_assist",
            executable="lka_fusion_node.py",
            name="lka_fusion_node",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                params_file,
                {
                    "enable_lka": enable_lka.lower() in ("1", "true", "yes"),
                    "debug_print": debug_flag,
                },
            ],
        ),

        ExecuteProcess(
            cmd=record_cmd,
            output="screen",
            # Let bag record own its PID so SIGINT closes it cleanly.
            sigterm_timeout="8",
            sigkill_timeout="12",
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("lane_keep_assist")
    params_default = os.path.join(pkg_share, "config", "lka_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("params_file",   default_value=params_default),
        DeclareLaunchArgument("enable_lka",    default_value="true"),
        DeclareLaunchArgument("shadow",        default_value="false",
                              description="Force enable_lka=false (benchmark mode)"),
        DeclareLaunchArgument("debug_print",   default_value="false"),
        DeclareLaunchArgument("bag_out",       default_value="~/lka_bags/run",
                              description="Output bag directory (expanded via ~)"),
        DeclareLaunchArgument("record_topics", default_value="",
                              description='Space-separated topic list; empty → curated default; "--all" → everything'),
        OpaqueFunction(function=_launch_setup),
    ])
