#!/usr/bin/env python3
"""
Camera Reader Node — ROS2

Reads 4 RTSP camera streams from NUC mediamtx server via OpenCV FFMPEG backend
(TCP, low-latency), publishes as sensor_msgs/CompressedImage.

RTSP sources (raw, no Tele overlay):
  rtsp://<nuc_ip>:8554/camera_front   640x360 H264 30fps
  rtsp://<nuc_ip>:8554/camera_left
  rtsp://<nuc_ip>:8554/camera_right
  rtsp://<nuc_ip>:8554/camera_back

ROS2 topics:
  /camera_front/camera/image_raw/compressed
  /camera_left/camera/image_raw/compressed
  /camera_right/camera/image_raw/compressed
  /camera_back/camera/image_raw/compressed
"""

import os
import time
import threading
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

from behaviour_cloning_ros2.rtsp_camera import CameraStream, set_ffmpeg_env

set_ffmpeg_env()


class CameraReaderNode(Node):
    """
    ROS2 node: RTSP → CompressedImage publisher.

    Parameters (all settable via --ros-args -p):
      nuc_ip         string  '192.168.198.109'
      rtsp_port      int     8554
      publish_rate   int     30      Hz publish to ROS2
      jpeg_quality   int     80      0-100
      enable_front/left/right/back  bool  true
    """

    def __init__(self):
        super().__init__('camera_reader_node')

        self.declare_parameter('publish_rate', 30)
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('enable_front', True)
        self.declare_parameter('enable_left',  True)
        self.declare_parameter('enable_right', True)
        self.declare_parameter('enable_back',  True)

        publish_rate = self.get_parameter('publish_rate').value
        self._jpeg_q = self.get_parameter('jpeg_quality').value

        # Direct camera IPs (V19) — không qua NUC relay, latency thấp nhất
        _DIRECT_CAMS = [
            ('front', 'rtsp://192.169.2.123:5005/routecam',
             '/camera_front/camera/image_raw/compressed',
             self.get_parameter('enable_front').value),
            ('left',  'rtsp://192.169.2.124:5005/routecam',
             '/camera_left/camera/image_raw/compressed',
             self.get_parameter('enable_left').value),
            ('right', 'rtsp://192.169.2.122:5005/routecam',
             '/camera_right/camera/image_raw/compressed',
             self.get_parameter('enable_right').value),
            ('back',  'rtsp://192.169.2.120:5005/routecam',
             '/camera_back/camera/image_raw/compressed',
             self.get_parameter('enable_back').value),
        ]

        self.get_logger().info(
            f'Direct camera IPs | rate={publish_rate}Hz | jpeg={self._jpeg_q}'
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self._cam_streams: dict[str, CameraStream]   = {}
        self._cam_pubs:    dict[str, object]          = {}

        for name, url, topic, enabled in _DIRECT_CAMS:
            if not enabled:
                self.get_logger().info(f"  camera '{name}': disabled")
                continue
            s = CameraStream(name, url)
            s.start()
            self._cam_streams[name] = s
            self._cam_pubs[name] = self.create_publisher(CompressedImage, topic, qos)
            self.get_logger().info(f"  camera '{name}': {url} → {topic}")

        self._enc_param  = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_q]
        self._pub_cnt    = {k: 0 for k in self._cam_streams}
        self._stats_ts   = time.time()
        self._pub_period = 1.0 / publish_rate

        # Daemon thread — bypasses ROS2 executor, immune to CPU load spikes
        self._running    = True
        self._pub_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._pub_thread.start()

    def _publish_loop(self):
        """Daemon thread: publish at fixed rate, independent of ROS2 executor."""
        next_t = time.monotonic()
        while self._running:
            # Precise rate control: accumulate expected time to avoid drift
            now = time.monotonic()
            sleep_t = next_t - now
            if sleep_t > 0:
                time.sleep(sleep_t)
            next_t += self._pub_period
            # Prevent runaway catch-up if we fall behind by more than 1 period
            if next_t < time.monotonic():
                next_t = time.monotonic() + self._pub_period

            stamp = self.get_clock().now().to_msg()

            for name, stream in self._cam_streams.items():
                # V22-perf: lazy publish — skip JPEG encode if nobody subscribes
                if self._cam_pubs[name].get_subscription_count() == 0:
                    continue

                frame, _ = stream.get_frame()
                if frame is None:
                    continue

                ok, buf = cv2.imencode('.jpg', frame, self._enc_param)
                if not ok:
                    continue

                msg                  = CompressedImage()
                msg.header.stamp     = stamp
                msg.header.frame_id  = f'camera_{name}'
                msg.format           = 'jpeg'
                msg.data             = buf.tobytes()

                self._cam_pubs[name].publish(msg)
                self._pub_cnt[name] += 1

            # stats every 10s
            now_wall = time.time()
            if now_wall - self._stats_ts >= 10.0:
                dt    = now_wall - self._stats_ts
                rates = ', '.join(f"{k}:{v/dt:.1f}Hz" for k, v in self._pub_cnt.items())
                self.get_logger().info(f'Publish rates — {rates}')
                self._pub_cnt  = {k: 0 for k in self._cam_streams}
                self._stats_ts = now_wall

    def destroy_node(self):
        self._running = False
        for s in self._cam_streams.values():
            s.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
