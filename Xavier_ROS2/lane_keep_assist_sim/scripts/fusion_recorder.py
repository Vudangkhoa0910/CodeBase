#!/usr/bin/env python3
"""Subscriber that records the fused output stream to CSV.

Run alongside ``sumtn_publisher_sim.py`` + ``servo_publisher_sim.py`` +
``lka_fusion_node`` to capture a trace of the on-robot ROS graph, which can
then be diffed against the offline runner's CSV to prove the ROS layer
doesn't change behaviour.

Usage::

    ros2 run lane_keep_assist fusion_recorder.py \
        --ros-args -p output:=/tmp/lka_bulldog.csv
"""

from __future__ import annotations

import csv
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from cargobot_msgs.msg import LaneFollowing
except ImportError as e:
    raise ImportError("cargobot_msgs not found — build workspace first") from e


class FusionRecorder(Node):
    def __init__(self) -> None:
        super().__init__("fusion_recorder")
        self.declare_parameter("output", "/tmp/lka_fusion_record.csv")
        out = str(self.get_parameter("output").value)
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)

        self._t0 = time.time()
        self._fh = open(out, "w", newline="")
        self._w = csv.writer(self._fh)
        self._w.writerow([
            "t", "angular_out", "linear_out",
            "model_name", "lane_follow_ready", "enable_lane_follow",
            "debug",
        ])
        self._last_debug = ""
        self._last_msg: LaneFollowing | None = None

        self.create_subscription(LaneFollowing, "/lane_follow_cmd",
                                 self._cb_fused, 10)
        self.create_subscription(String, "/lka_fusion_debug",
                                 self._cb_debug, 10)

        self.get_logger().info(f"[FusionRec] → {out}")
        self._out_path = out

    def _cb_debug(self, msg: String) -> None:
        self._last_debug = msg.data

    def _cb_fused(self, msg: LaneFollowing) -> None:
        self._last_msg = msg
        self._w.writerow([
            f"{time.time() - self._t0:.4f}",
            f"{msg.lane_follow_vel.angular.z:.4f}",
            f"{msg.lane_follow_vel.linear.x:.4f}",
            msg.model_name,
            int(msg.lane_follow_ready),
            int(msg.enable_lane_follow),
            self._last_debug,
        ])

    def destroy_node(self) -> bool:
        self._fh.close()
        self.get_logger().info(f"[FusionRec] closed {self._out_path}")
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FusionRecorder()

    def _shutdown(*_):
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)
    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
