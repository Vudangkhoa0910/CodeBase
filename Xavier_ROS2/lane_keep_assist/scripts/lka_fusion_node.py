#!/usr/bin/env python3
"""ROS 2 shell around :class:`lane_keep_assist.fusion.FusionState`.

All fusion math lives in the ``lane_keep_assist`` library so it can be
unit-tested and replayed offline. This node only:

1. declares ROS parameters → :class:`FusionConfig`
2. wires subscriptions (SUMTN raw cmd, servo correction + status,
   /map_status, /lka_enable) → state setters
3. runs a timer that calls :meth:`FusionState.step` and publishes the
   fused :class:`cargobot_msgs/LaneFollowing` on ``/lane_follow_cmd``.

The high-level command comes from ``cargobot_msgs/MapStatus`` on
``/map_status`` (route_planner_v2 @ 5 Hz). Values are normalised from
the planner's encoding (``0=straight, 1=LEFT, -1=RIGHT``) to the LKA
internal enum via :func:`normalize_high_cmd`. The simulator shim
publishes the same topic with the same encoding.

See ``lane_keep_assist/fusion.py`` for the fusion algorithm and
``test/test_fusion.py`` for guard-by-guard unit tests.
"""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32MultiArray, String

try:
    from cargobot_msgs.msg import LaneFollowing, MapStatus
except ImportError as e:
    raise ImportError("cargobot_msgs not found — build workspace first") from e

from lane_keep_assist.fusion import (
    HIGH_CMD_FWD,
    FusionConfig,
    FusionState,
    normalize_high_cmd,
)
from lane_keep_assist.servo_status import parse_servo_status
from lane_keep_assist.wire import encode as wire_encode


class LKAFusionNode(Node):
    def __init__(self) -> None:
        super().__init__("lka_fusion_node")

        # ── Parameters ────────────────────────────────────────────────────
        self.declare_parameter("max_correction", 0.15)
        self.declare_parameter("k_corr", 0.18)
        self.declare_parameter("correction_ema", 0.12)
        self.declare_parameter("deadband_err_px", 80.0)
        self.declare_parameter("confidence_threshold", 0.6)
        self.declare_parameter("correction_timeout", 0.5)
        self.declare_parameter("slew_rate", 2.0)
        self.declare_parameter("publish_hz", 30.0)
        self.declare_parameter("enable_lka", True)
        self.declare_parameter("debug_print", False)
        self.declare_parameter("post_turn_cooldown_s", 1.5)
        self.declare_parameter("reengage_ramp_s", 0.5)
        self.declare_parameter("high_cmd_stale_timeout", 1.0)
        self.declare_parameter("saturation_threshold", 0.0)

        cfg = FusionConfig(
            max_correction=float(self.get_parameter("max_correction").value),
            k_corr=float(self.get_parameter("k_corr").value),
            correction_ema=float(self.get_parameter("correction_ema").value),
            deadband_err_px=float(self.get_parameter("deadband_err_px").value),
            confidence_threshold=float(self.get_parameter("confidence_threshold").value),
            correction_timeout=float(self.get_parameter("correction_timeout").value),
            slew_rate=float(self.get_parameter("slew_rate").value),
            publish_hz=float(self.get_parameter("publish_hz").value),
            post_turn_cooldown_s=float(self.get_parameter("post_turn_cooldown_s").value),
            reengage_ramp_s=float(self.get_parameter("reengage_ramp_s").value),
            high_cmd_stale_timeout=float(self.get_parameter("high_cmd_stale_timeout").value),
            saturation_threshold=float(self.get_parameter("saturation_threshold").value),
        )
        self.state = FusionState(
            cfg,
            enable_lka=bool(self.get_parameter("enable_lka").value),
        )
        self.debug = bool(self.get_parameter("debug_print").value)

        # We hold the most recent AI msg so we can propagate its
        # ready/enable/frame_id/model_name fields onto the fused output.
        self._ai_msg: LaneFollowing | None = None
        self._last_log_t = 0.0

        # Cached side-channel signals for wire encoding (FusionResult doesn't
        # carry these — they're inputs, not fusion outputs).
        self._err_px: float = 0.0
        self._confidence: float = 0.0
        self._high_cmd: int = HIGH_CMD_FWD

        # ── Subscriptions ────────────────────────────────────────────────
        self.create_subscription(LaneFollowing, "/lane_follow_cmd_raw", self._cb_ai, 1)
        self.create_subscription(Twist, "/lateral_servo_correction", self._cb_correction, 10)
        self.create_subscription(String, "/lateral_servo_status", self._cb_servo_status, 10)
        # Route planner publishes MapStatus @ 5 Hz. high_cmd uses signed
        # int8 encoding (0/1/-1) — normalised via normalize_high_cmd().
        self.create_subscription(MapStatus, "/map_status", self._cb_map_status, 10)
        self.create_subscription(Bool, "/lka_enable", self._cb_enable, 10)

        # ── Publishers ───────────────────────────────────────────────────
        self.pub_fused = self.create_publisher(LaneFollowing, "/lane_follow_cmd", 10)
        self.pub_debug = self.create_publisher(String, "/lka_fusion_debug", 10)
        # Structured snapshot for TUI / rqt_plot / rosbag — tick-rate, wire.py layout.
        self.pub_state = self.create_publisher(Float32MultiArray, "/lka_fusion_state", 10)

        # ── Timer ────────────────────────────────────────────────────────
        self.create_timer(cfg.dt, self._fusion_loop)

        self.get_logger().info(
            f"[LKAFusion] started  hz={cfg.publish_hz:.0f} "
            f"max_corr={cfg.max_correction} k={cfg.k_corr} "
            f"ema={cfg.correction_ema} deadband={cfg.deadband_err_px}px "
            f"conf>={cfg.confidence_threshold} slew={cfg.slew_rate} "
            f"cooldown={cfg.post_turn_cooldown_s}s ramp={cfg.reengage_ramp_s}s "
            f"hc_stale={cfg.high_cmd_stale_timeout}s "
            f"sat_thr={cfg.saturation_threshold} "
            f"enable_lka={self.state.enabled}"
        )

    # ── Callbacks ─────────────────────────────────────────────────────────

    def _cb_ai(self, msg: LaneFollowing) -> None:
        self._ai_msg = msg
        self.state.set_ai(
            angular=msg.lane_follow_vel.angular.z,
            linear=msg.lane_follow_vel.linear.x,
            now=time.time(),
        )

    def _cb_correction(self, msg: Twist) -> None:
        self.state.set_correction(angular_raw=msg.angular.z, now=time.time())

    def _cb_servo_status(self, msg: String) -> None:
        status = parse_servo_status(msg.data)
        if status is not None:
            self._err_px = status.err_px
            self._confidence = status.confidence
            self.state.set_servo_status(err_px=status.err_px, confidence=status.confidence)

    def _cb_map_status(self, msg: MapStatus) -> None:
        # Planner encoding (0/1/-1) → LKA internal enum (0/1/2).
        self._high_cmd = normalize_high_cmd(msg.high_cmd)
        self.state.set_high_cmd(self._high_cmd, now=time.time())

    def _cb_enable(self, msg: Bool) -> None:
        new_val = bool(msg.data)
        if new_val != self.state.enabled:
            self.get_logger().info(f"[LKAFusion] enable_lka → {new_val}")
        self.state.set_enable(new_val)

    # ── Fusion loop ───────────────────────────────────────────────────────

    def _fusion_loop(self) -> None:
        now = time.time()
        result = self.state.step(now)
        if result is None or self._ai_msg is None:
            return

        out = LaneFollowing()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._ai_msg.header.frame_id
        out.lane_follow_ready = self._ai_msg.lane_follow_ready
        out.enable_lane_follow = self._ai_msg.enable_lane_follow
        out.lane_follow_vel.linear.x = float(result.linear_out)
        out.lane_follow_vel.angular.z = float(result.angular_out)
        out.model_name = f"{self._ai_msg.model_name}+LKA"
        out.stuck_camera = self._ai_msg.stuck_camera
        self.pub_fused.publish(out)

        # Structured snapshot every tick (30 Hz default). Cheap: ~12 floats.
        self.pub_state.publish(Float32MultiArray(data=wire_encode(
            result,
            high_cmd=self._high_cmd,
            enable=self.state.enabled,
            err_px=self._err_px,
            confidence=self._confidence,
        )))

        if (now - self._last_log_t) > 0.5:
            self._last_log_t = now
            dbg = (
                f"ai={result.ai_angular:+.3f} corr_raw={result.corr_raw:+.3f} "
                f"ema={result.ema_corr:+.3f} offset={result.offset:+.3f} "
                f"out={result.angular_out:+.3f} mask={result.mask_reason.value} "
                f"en={int(self.state.enabled)}"
            )
            self.pub_debug.publish(String(data=dbg))
            if self.debug:
                self.get_logger().info(f"[LKAFusion] {dbg}")

    # ── Shutdown ──────────────────────────────────────────────────────────

    def destroy_node(self) -> bool:
        c = self.state.counters
        self.get_logger().info(
            f"[LKAFusion] totals frames={c.frames} corrections={c.corrections} "
            f"masked_by_reason={c.masked}"
        )
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LKAFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
