#!/usr/bin/env python3
"""Fake lateral-servo publisher paired with :mod:`sumtn_publisher_sim`.

Publishes onto ``/lateral_servo_correction`` (Twist) and
``/lateral_servo_status`` (String, matching the real producer's format), so
the real ``lka_fusion_node`` can be exercised without EgoLanesLite running.

Both publishers share the same scenario so their messages are time-aligned.

Usage::

    ros2 run lane_keep_assist servo_publisher_sim.py \
        --ros-args -p scenario:=deadband_mute
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from lane_keep_assist.scenarios import SCENARIOS
from lane_keep_assist.servo_status import DEFAULT_TARGET_ROWS


class ServoPublisherSim(Node):
    def __init__(self) -> None:
        super().__init__("servo_publisher_sim")
        self.declare_parameter("scenario", "straight_right_edge_drift")
        self.declare_parameter("hz", 30.0)
        self.declare_parameter("duration", 0.0)
        self.declare_parameter("loop", True)
        # Emulate servo crash: after this many seconds, stop publishing
        # corrections (status still flows). 0 = disabled.
        self.declare_parameter("freeze_after", 0.0)

        name = self.get_parameter("scenario").value
        if name not in SCENARIOS:
            raise ValueError(f"unknown scenario {name!r}")
        self.hz = float(self.get_parameter("hz").value)
        self.duration = float(self.get_parameter("duration").value) or 1e9
        self.loop = bool(self.get_parameter("loop").value)
        self.freeze_after = float(self.get_parameter("freeze_after").value) or None

        self.pub_corr = self.create_publisher(Twist, "/lateral_servo_correction", 10)
        self.pub_stat = self.create_publisher(String, "/lateral_servo_status", 10)

        self._scenario_name = name
        self._ticks = iter(SCENARIOS[name](self.duration, self.hz))
        self._t = 0.0
        self._dt = 1.0 / self.hz
        self.create_timer(self._dt, self._tick)

        self.get_logger().info(
            f"[ServoSim] scenario={name} hz={self.hz:.0f} "
            f"freeze_after={self.freeze_after}"
        )

    def _tick(self) -> None:
        try:
            tick = next(self._ticks)
        except StopIteration:
            if not self.loop:
                self.get_logger().info("[ServoSim] scenario finished")
                rclpy.shutdown()
                return
            self._ticks = iter(SCENARIOS[self._scenario_name](self.duration, self.hz))
            self._t = 0.0
            tick = next(self._ticks)

        # Correction (skip if servo-crash window active)
        if self.freeze_after is None or tick.t < self.freeze_after:
            tw = Twist()
            tw.angular.z = float(tick.corr_raw)
            self.pub_corr.publish(tw)

        # Status string mirrors the real producer format closely enough for
        # parse_servo_status() to recover err_px + confidence.
        rows = int(round(tick.confidence * DEFAULT_TARGET_ROWS))
        status = (
            f"err_px={int(tick.err_px):+d} err_norm={tick.err_px/468:+.3f} "
            f"dw={tick.corr_raw:+.3f} v={tick.ai_linear:.1f} "
            f"rows={rows} det={int(100*tick.confidence)}%"
        )
        self.pub_stat.publish(String(data=status))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ServoPublisherSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
