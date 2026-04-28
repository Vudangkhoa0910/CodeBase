#!/usr/bin/env python3
"""
pi_bridge_client.py — Chạy trong Xavier Docker (ROS2 Humble)
Kết nối TCP tới Pi (ROS1) để bridge topics hai chiều

Pi IP: 192.169.2.1, Port: 9191

Topics nhận từ Pi  → publish ROS2: /temperature/pi, /ping, /lid/status
Topics nhận từ ROS2 → gửi Pi:      /led_mode, /speaker_mode, /lid/cmd

Auto-reconnect: tự kết nối lại nếu Pi mất kết nối
"""
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16, Float32, Int8
from cargobot_msgs.msg import LidStatus, LidCmd

PI_HOST = '192.169.2.1'
PI_PORT = 9191
RECONNECT_SEC = 5.0


class PiBridgeClient(Node):
    def __init__(self):
        super().__init__('pi_bridge_client')

        # Params
        self.declare_parameter('pi_host', PI_HOST)
        self.declare_parameter('pi_port', PI_PORT)
        self.pi_host = self.get_parameter('pi_host').value
        self.pi_port = self.get_parameter('pi_port').value

        self._sock = None
        self._lock = threading.Lock()
        self._connected = False

        # --- Publishers (Pi → ROS2) ---
        self._temp_pub       = self.create_publisher(Int16,     '/temperature/pi', 10)
        self._ping_pub       = self.create_publisher(Float32,   '/ping',           10)
        self._lid_status_pub = self.create_publisher(LidStatus, '/lid/status',     10)

        # --- Subscribers (ROS2 → Pi) ---
        self.create_subscription(Int16,  '/led_mode',     self._on_led_mode,    10)
        self.create_subscription(Int8,   '/speaker_mode', self._on_speaker_mode, 10)
        self.create_subscription(LidCmd, '/lid/cmd',      self._on_lid_cmd,     10)

        self.get_logger().info(
            f'[PiBridge] Connecting to Pi {self.pi_host}:{self.pi_port} ...'
        )

        # Kết nối Pi trong thread riêng
        t = threading.Thread(target=self._connect_loop, daemon=True)
        t.start()

    # =========================================================================
    # Connection management
    # =========================================================================
    def _connect_loop(self):
        """Tự kết nối lại khi mất Pi."""
        while rclpy.ok():
            try:
                self.get_logger().info(
                    f'[PiBridge] Trying {self.pi_host}:{self.pi_port} ...'
                )
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(5.0)
                sock.connect((self.pi_host, self.pi_port))
                sock.settimeout(None)
                self._sock = sock
                self._connected = True
                self.get_logger().info('[PiBridge] Connected to Pi!')
                self._recv_loop(sock)
            except ConnectionRefusedError:
                self.get_logger().warn(
                    f'[PiBridge] Pi refused. Retry in {RECONNECT_SEC}s...'
                )
            except OSError as e:
                self.get_logger().warn(f'[PiBridge] Connect error: {e}')
            finally:
                self._connected = False
                self._sock = None
            time.sleep(RECONNECT_SEC)

    def _recv_loop(self, sock):
        """Nhận JSON lines từ Pi và dispatch sang ROS2."""
        buf = ''
        try:
            while rclpy.ok():
                chunk = sock.recv(4096).decode()
                if not chunk:
                    break
                buf += chunk
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    line = line.strip()
                    if line:
                        try:
                            self._dispatch(json.loads(line))
                        except json.JSONDecodeError as e:
                            self.get_logger().warn(f'[PiBridge] JSON error: {e}')
        except OSError as e:
            self.get_logger().warn(f'[PiBridge] Recv error: {e}')
        finally:
            sock.close()
            self.get_logger().warn('[PiBridge] Disconnected from Pi')

    # =========================================================================
    # Pi → ROS2 dispatch
    # =========================================================================
    def _dispatch(self, msg):
        topic = msg.get('t')
        d = msg.get('d', {})
        if topic == '/temperature/pi':
            m = Int16()
            m.data = int(d['data'])
            self._temp_pub.publish(m)
        elif topic == '/ping':
            m = Float32()
            m.data = float(d['data'])
            self._ping_pub.publish(m)
        elif topic == '/lid/status':
            m = LidStatus()
            m.status      = int(d.get('status', 0))
            m.current     = float(d.get('current', 0.0))
            m.voltage     = float(d.get('voltage', 0.0))
            m.button_state = int(d.get('button_state', 0))
            m.error       = int(d.get('error', 0))
            m.header.stamp = self.get_clock().now().to_msg()
            self._lid_status_pub.publish(m)

    # =========================================================================
    # ROS2 → Pi send
    # =========================================================================
    def _send(self, topic, data_dict):
        if not self._connected or self._sock is None:
            return
        try:
            line = json.dumps({'t': topic, 'd': data_dict}) + '\n'
            with self._lock:
                self._sock.sendall(line.encode())
        except OSError as e:
            self.get_logger().warn(f'[PiBridge] Send error: {e}')
            self._sock = None
            self._connected = False

    def _on_led_mode(self, msg):
        self._send('/led_mode', {'data': msg.data})

    def _on_speaker_mode(self, msg):
        self._send('/speaker_mode', {'data': msg.data})

    def _on_lid_cmd(self, msg):
        self._send('/lid/cmd', {'lid_cmd': msg.lid_cmd})


def main(args=None):
    rclpy.init(args=args)
    node = PiBridgeClient()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
