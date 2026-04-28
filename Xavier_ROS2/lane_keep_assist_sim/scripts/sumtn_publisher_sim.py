#!/usr/bin/env python3
"""Fake SUMTN publisher for on-robot / bringup smoke tests.

Replays a scenario from :mod:`sim.scenarios` onto ``/lane_follow_cmd_raw``
(same topic our launch file maps the real SUMTN onto), plus drives
``/map_status`` and ``/lka_enable`` so one node covers the planner side
of the LKA inputs. Scenarios declare ``high_cmd`` in the LKA internal
encoding (0=FWD, 1=RIGHT, 2=LEFT); this node converts back to the
MapStatus encoding (0=straight, 1=LEFT, -1=RIGHT) on the wire so the
fusion node's normalisation stays exercised end-to-end.

This is *not* a replacement for test_scenarios.py — that's the ground truth.
This node just lets you see the same inputs flowing through the full ROS
stack on Bulldog04 before hooking up the real camera.

Usage::

    ros2 run lane_keep_assist sumtn_publisher_sim.py \
        --ros-args -p scenario:=straight_right_edge_drift
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

try:
    from cargobot_msgs.msg import LaneFollowing, MapStatus
except ImportError as e:
    raise ImportError("cargobot_msgs not found — build workspace first") from e

from lane_keep_assist.fusion import HIGH_CMD_FWD, HIGH_CMD_LEFT, HIGH_CMD_RIGHT
from lane_keep_assist.scenarios import SCENARIOS


def _lka_to_map_status(lka_cmd: int) -> int:
    """Inverse of ``fusion.normalize_high_cmd`` for sim wire encoding."""
    if lka_cmd == HIGH_CMD_LEFT:
        return 1      # MapStatus convention: 1 = LEFT
    if lka_cmd == HIGH_CMD_RIGHT:
        return -1     # MapStatus convention: -1 = RIGHT
    return 0          # HIGH_CMD_FWD / unknown → straight


class SUMTNPublisherSim(Node):
    def __init__(self) -> None:
        super().__init__("sumtn_publisher_sim")
        self.declare_parameter("scenario", "straight_right_edge_drift")
        self.declare_parameter("hz", 30.0)
        self.declare_parameter("duration", 0.0)      # 0 = loop forever
        self.declare_parameter("loop", True)

        name = self.get_parameter("scenario").value
        if name not in SCENARIOS:
            raise ValueError(f"unknown scenario {name!r}. "
                             f"Available: {sorted(SCENARIOS)}")
        self.hz = float(self.get_parameter("hz").value)
        self.duration = float(self.get_parameter("duration").value) or 1e9
        self.loop = bool(self.get_parameter("loop").value)

        self.pub_ai = self.create_publisher(LaneFollowing, "/lane_follow_cmd_raw", 1)
        self.pub_map = self.create_publisher(MapStatus, "/map_status", 1)
        self.pub_en = self.create_publisher(Bool, "/lka_enable", 1)

        self._scenario_name = name
        self._ticks = iter(SCENARIOS[name](self.duration, self.hz))
        self.create_timer(1.0 / self.hz, self._tick)

        self.get_logger().info(
            f"[SUMTNSim] scenario={name} hz={self.hz:.0f} loop={self.loop}"
        )

    def _tick(self) -> None:
        try:
            tick = next(self._ticks)
        except StopIteration:
            if not self.loop:
                self.get_logger().info("[SUMTNSim] scenario finished — shutting down")
                rclpy.shutdown()
                return
            self._ticks = iter(SCENARIOS[self._scenario_name](self.duration, self.hz))
            tick = next(self._ticks)

        ai = LaneFollowing()
        ai.header.stamp = self.get_clock().now().to_msg()
        ai.header.frame_id = "sim"
        ai.lane_follow_ready = True
        ai.enable_lane_follow = True
        ai.lane_follow_vel.linear.x = float(tick.ai_linear)
        ai.lane_follow_vel.angular.z = float(tick.ai_angular)
        ai.model_name = "sim_sumtn"
        ai.stuck_camera = False
        self.pub_ai.publish(ai)

        ms = MapStatus()
        ms.header.stamp = ai.header.stamp
        ms.header.frame_id = "sim"
        ms.service = 0
        ms.high_cmd = _lka_to_map_status(int(tick.high_cmd))
        ms.width_of_path = 0.0
        self.pub_map.publish(ms)

        self.pub_en.publish(Bool(data=bool(tick.enable_lka)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SUMTNPublisherSim()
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
