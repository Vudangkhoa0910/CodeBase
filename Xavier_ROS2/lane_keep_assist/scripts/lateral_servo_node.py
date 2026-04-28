#!/usr/bin/env python3
"""
lateral_servo_node.py — Visual Lateral Servo (ROS2 Node)
=========================================================
Đọc camera → EgoLanesLite detect vạch phải → so sánh với outer green boundary
của bulldog_overlay.png → publish cmd_vel.

Pipeline:
  RTSP camera (thread)
    → EgoLanesLite (ONNX)         [detect right lane marking]
    → compare vs overlay ref       [outer right green edge]
    → P-controller → Twist
    → publish /lateral_servo_cmd         (geometry_msgs/Twist — standalone/debug)
    → publish /lateral_servo_correction  (geometry_msgs/Twist — angular-only offset
                                          consumed by lka_fusion_node)

NOTE: This node NO LONGER publishes /lane_follow_cmd directly. When running with
SUMTN, the correction is fused by lka_fusion_node (see lka_fusion_node.py). Set
param publish_lane_follow:=true only for standalone/replace-AI testing (conflicts
with SUMTN if both publish /lane_follow_cmd).

Velocity logic (REP-103: +z = LEFT/CCW):
  linear.x  = linear_speed param  (forward speed, constant)
  angular.z = clip(-Kp * error_norm, -max_dw, max_dw)
    error_norm > 0 → detection bên PHẢI reference → robot lệch TRÁI → quẹo PHẢI (z<0)
    error_norm < 0 → detection bên TRÁI reference → robot lệch PHẢI → quẹo TRÁI (z>0)
    error_norm ≈ 0 → on target

ROS2 params:
  camera_url    : rtsp://192.169.2.123:5005/routecam
  overlay_path  : <pkg_share>/bulldog_overlay.png  (installed by CMakeLists)
  model_path    : <pkg_share>/models/EgoLanesLite_FP32.onnx  (installed by CMakeLists)
  linear_speed  : 0.5   (m/s, forward speed — tune for testing)
  kp            : 0.8   (proportional gain)
  max_dw        : 0.40  (rad/s angular clamp)
  publish_hz    : 15.0
  debug_print   : false

Usage (thử nghiệm đường thẳng):
  ros2 run safety lateral_servo_node \\
      --ros-args \\
      -p camera_url:=rtsp://192.169.2.123:5005/routecam \\
      -p linear_speed:=0.5 \\
      -p kp:=0.8

  Sau khi kiểm tra visual, tăng dần linear_speed (0.5 → 1.0 → 1.5 m/s)
"""

import os
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String

try:
    from cargobot_msgs.msg import LaneFollowing
    _HAS_LANE_FOLLOW_MSG = True
except ImportError:
    _HAS_LANE_FOLLOW_MSG = False

try:
    from cargobot_msgs.msg import MapStatus
    _HAS_MAP_STATUS_MSG = True
except ImportError:
    _HAS_MAP_STATUS_MSG = False

# /map_status.high_cmd convention (route_planner_v2):
#   0 = Go straight, 1 = Turn LEFT, -1 = Turn RIGHT
HLC_FWD   = 0
HLC_LEFT  = 1
HLC_RIGHT = -1

# ─── EgoLanesLite constants ───────────────────────────────────────────────────
CH_LEFT         = 0
CH_RIGHT        = 1
LANE_THRESH     = 0.45
MODEL_W, MODEL_H = 640, 320
ROW_START_FRAC  = 0.45
ROW_END_FRAC    = 0.90
_IMAGENET_MEAN  = np.array([0.485, 0.456, 0.406], dtype=np.float32)
_IMAGENET_STD   = np.array([0.229, 0.224, 0.225], dtype=np.float32)

# ─── Defaults ─────────────────────────────────────────────────────────────────
# By default we consume frames from behaviour_cloning_ros2's shared publisher
# (/ai/camera/front/bgr) to avoid a duplicate HEVC decode on Xavier NX. Set
# camera_topic:='' to fall back to the legacy direct-RTSP path (dev/standalone).
DEFAULT_CAMERA_TOPIC = "/ai/camera/front/bgr"
DEFAULT_CAMERA_URL  = "rtsp://192.169.2.123:5005/routecam"
DEFAULT_LINEAR_SPEED = 0.5   # m/s — thử nghiệm đường thẳng
DEFAULT_KP           = 0.5   # aligned with lka_params.yaml (validated baseline)
DEFAULT_MAX_DW       = 0.40  # rad/s
DEFAULT_PUBLISH_HZ   = 15.0
SMOOTH_WINDOW        = 10    # frames for moving average
RECONNECT_DELAY      = 2.0   # s
FRAME_TIMEOUT        = 3.0   # s — camera stale → stop


# ─── Inference helpers ────────────────────────────────────────────────────────

def _build_session(model_path: str) -> ort.InferenceSession:
    """Build ONNX session, preferring CUDA → CPU.

    TensorRT was evaluated but partitions EgoLanesLite into ~16 subgraphs
    and ships a 140s+ session init even with a warm on-disk cache — not
    viable for a node that must come up quickly. Plain CUDA keeps GPU
    inference active (offloads work from the ROS timer thread) with a
    <2s cold start.
    """
    providers: list = []
    available = ort.get_available_providers()
    if "CUDAExecutionProvider" in available:
        providers.append("CUDAExecutionProvider")
    providers.append("CPUExecutionProvider")
    return ort.InferenceSession(model_path, providers=providers)


def _infer(sess: ort.InferenceSession, frame_bgr: np.ndarray) -> np.ndarray:
    """Return sigmoid probs (3, H, W)."""
    img = cv2.resize(frame_bgr, (MODEL_W, MODEL_H))
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    inp = ((img - _IMAGENET_MEAN) / _IMAGENET_STD).transpose(2, 0, 1)[np.newaxis]
    logits = sess.run(None, {"input": inp})[0][0]
    return 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))


def _load_overlay(overlay_path: str, target_w: int, target_h: int):
    """
    Load bulldog_overlay.png → extract outer right green edge per row.
    Returns right_ref_xs: array (target_h,) float32, -1 if no ref at that row.
    """
    img = cv2.imread(overlay_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(f"Overlay not found: {overlay_path}")
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)

    src_h, src_w = img.shape[:2]
    scale = min(target_w / src_w, target_h / src_h)
    sw, sh = int(src_w * scale), int(src_h * scale)
    canvas = np.zeros((target_h, target_w, 4), np.uint8)
    ox = (target_w - sw) // 2
    canvas[0:sh, ox:ox + sw] = cv2.resize(img, (sw, sh), cv2.INTER_LINEAR)

    bgr     = canvas[:, :, :3]
    visible = (canvas[:, :, 3] > 30).astype(np.uint8)
    hsv     = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    green   = cv2.inRange(hsv, np.array([35, 80, 80]), np.array([85, 255, 255])) & visible

    mid = target_w // 2
    right_ref_xs = np.full(target_h, -1.0, dtype=np.float32)
    xs = np.arange(target_w)
    for r in range(target_h):
        gi = np.where((green[r] > 0) & (xs >= mid))[0]
        if len(gi):
            right_ref_xs[r] = float(gi[-1])  # rightmost = outer edge

    valid = (right_ref_xs >= 0).sum()
    return right_ref_xs, valid


def _scannable_rows(right_ref_xs: np.ndarray, orig_w: int, orig_h: int) -> int:
    """Number of overlay rows that survive bot_start + ref-exists filters.

    This is the denominator for `confidence = n_rows / target_rows`. It must
    match the set of rows `_compute_error` actually iterates — so the division
    is resolution-aware (720p Bulldog05 ≈ 109, 360p Bulldog04 ≈ 112).
    """
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sy = orig_h / MODEL_H
    bot_start = int(orig_h * 0.55)
    n = 0
    for r in range(row0, row1):
        orig_r = int(r * sy)
        if orig_r < bot_start:
            continue
        if right_ref_xs[orig_r] < 0:
            continue
        n += 1
    return max(n, 1)


def _compute_error(probs: np.ndarray, right_ref_xs: np.ndarray,
                   orig_w: int, orig_h: int):
    """
    Compute lateral error: right_mark_x − ref_x (outer green boundary).
    Returns (err_px, err_norm, n_rows, err_near, err_mid, err_far).
    err_norm in [-1, 1], normalised by orig_w/4.
    Band medians split the ROI into thirds by orig_r:
      near = bottom third (closest to robot), far = top third (furthest).
    Any empty band returns 0.0 (interpret alongside n_rows).

    Vectorised over the ROI rows (was a Python for-loop that hit the GIL
    every frame at 15 Hz).
    """
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sx, sy = orig_w / MODEL_W, orig_h / MODEL_H
    bot_start = int(orig_h * 0.55)

    right_mask = probs[CH_RIGHT, row0:row1] > LANE_THRESH       # (R, W) bool
    row_sum    = right_mask.sum(axis=1)                          # (R,)
    has_mark   = row_sum >= 3

    # Map model-space rows → overlay-space rows in one shot.
    rows       = np.arange(row0, row1, dtype=np.int32)
    orig_rs    = (rows * sy).astype(np.int32)
    in_roi     = orig_rs >= bot_start
    refs       = right_ref_xs[orig_rs]                           # (R,)
    ref_ok     = refs >= 0

    keep = has_mark & in_roi & ref_ok
    if not np.any(keep):
        return 0.0, 0.0, 0, 0.0, 0.0, 0.0

    # Mean column index per row where mask is True (safe-guarded against /0).
    col_idx   = np.arange(right_mask.shape[1], dtype=np.float32)
    safe_sum  = np.maximum(row_sum, 1).astype(np.float32)
    rx_mean   = (right_mask.astype(np.float32) * col_idx).sum(axis=1) / safe_sum

    errors    = (rx_mean * sx - refs)[keep]
    kept_rs   = orig_rs[keep]

    err_px   = float(np.median(errors))
    err_norm = float(np.clip(err_px / (orig_w / 4.0), -1.0, 1.0))

    # Band decomposition: split kept_rs range into equal thirds. Biggest
    # orig_r = closest to robot (near), smallest = furthest (far).
    r_lo, r_hi = int(kept_rs.min()), int(kept_rs.max())
    span = max(r_hi - r_lo, 1)
    t1 = r_lo + span // 3
    t2 = r_lo + (2 * span) // 3
    far_m  = errors[kept_rs <= t1]
    mid_m  = errors[(kept_rs > t1) & (kept_rs <= t2)]
    near_m = errors[kept_rs > t2]
    err_far  = float(np.median(far_m))  if far_m.size  else 0.0
    err_mid  = float(np.median(mid_m))  if mid_m.size  else 0.0
    err_near = float(np.median(near_m)) if near_m.size else 0.0
    return err_px, err_norm, int(errors.size), err_near, err_mid, err_far


# ─── ROS2 Node ────────────────────────────────────────────────────────────────

class LateralServoNode(Node):
    def __init__(self):
        super().__init__("lateral_servo_node")

        # ── Declare params ────────────────────────────────────────────────────
        self.declare_parameter("camera_topic",  DEFAULT_CAMERA_TOPIC)
        self.declare_parameter("camera_url",    DEFAULT_CAMERA_URL)
        self.declare_parameter("overlay_path",  "")
        self.declare_parameter("model_path",    "")
        self.declare_parameter("linear_speed",  DEFAULT_LINEAR_SPEED)
        self.declare_parameter("kp",            DEFAULT_KP)
        self.declare_parameter("max_dw",        DEFAULT_MAX_DW)
        self.declare_parameter("publish_hz",    DEFAULT_PUBLISH_HZ)
        self.declare_parameter("debug_print",   False)
        self.declare_parameter("publish_lane_follow", False)  # standalone/replace-AI only
        self.declare_parameter("publish_debug_image", False)
        self.declare_parameter("debug_image_every_n", 3)    # at 15 Hz → 5 Hz output
        self.declare_parameter("debug_jpeg_quality", 70)
        # Lateral bias in pixels applied to err_px before the P-controller.
        # Positive → robot equilibrates closer to the RIGHT kerb (dịch phải).
        # At 640×360 with ~60° HFoV ≈ 2.8 px/cm, so 15-30 px ≈ 5-10 cm.
        # Tunable at runtime: ros2 param set /lateral_servo_node right_edge_bias_px 20.0
        self.declare_parameter("right_edge_bias_px", 0.0)
        # Dead-zone on smoothed err_norm. Below this magnitude the P-controller
        # produces 0 — suppresses low-amplitude "fine-tuning" wobble. Above, a
        # linear shift keeps output continuous (no jump at the boundary).
        # Typical: 0.02-0.05. Live-tunable.
        self.declare_parameter("err_deadband_norm", 0.0)
        # Slew-rate limit on angular_z output (rad/s²). Caps |Δdw|/dt between
        # publish ticks — makes steering transitions smooth even when the
        # controller commands a big step. 0 = disabled. Typical: 1.5-3.0.
        self.declare_parameter("max_dw_rate", 0.0)

        # ── HLC-driven turn handling ──────────────────────────────────────────
        # Subscribe /map_status (cargobot_msgs/MapStatus) from route_planner_v2.
        # When high_cmd != 0 the node switches from P-control → open-loop turn
        # feedforward. Magnitudes were taken from the a10_turn_a8 reference bag
        # (human turn peak wz ≈ +0.156 rad/s @ 1.3 m/s, +26°/3.5s).
        self.declare_parameter("map_status_topic",       "/map_status")
        self.declare_parameter("turn_angular_magnitude", 0.15)   # rad/s
        self.declare_parameter("turn_linear_speed",      0.30)   # m/s during turn
        # After HLC returns to FWD, ramp angular back from 0 to the P-controller
        # output over this window (s) to avoid a sudden yaw snap.
        self.declare_parameter("reengage_ramp_s",        0.5)

        cam_topic    = self.get_parameter("camera_topic").value
        cam_url      = self.get_parameter("camera_url").value
        # Assets are installed by CMakeLists into share/lane_keep_assist/.
        # Resolve via ament so the paths survive colcon install/symlink-install.
        pkg_share = Path(get_package_share_directory("lane_keep_assist"))
        overlay_path = self.get_parameter("overlay_path").value or str(
            pkg_share / "bulldog_overlay.png"
        )
        model_path   = self.get_parameter("model_path").value or str(
            pkg_share / "models" / "EgoLanesLite_FP32.onnx"
        )
        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.kp           = float(self.get_parameter("kp").value)
        self.max_dw       = float(self.get_parameter("max_dw").value)
        pub_hz            = float(self.get_parameter("publish_hz").value)
        self.debug        = bool(self.get_parameter("debug_print").value)
        self._publish_lane_follow = bool(
            self.get_parameter("publish_lane_follow").value
        )
        self._publish_debug_image = bool(
            self.get_parameter("publish_debug_image").value
        )
        self._debug_every_n = max(
            1, int(self.get_parameter("debug_image_every_n").value)
        )
        self._debug_jpeg_q = int(self.get_parameter("debug_jpeg_quality").value)

        # HLC turn params (cached at startup; magnitudes live-tunable via ros2 param set).
        self._map_status_topic = str(self.get_parameter("map_status_topic").value)
        self._turn_ang_mag     = float(self.get_parameter("turn_angular_magnitude").value)
        self._turn_lin_speed   = float(self.get_parameter("turn_linear_speed").value)
        self._reengage_ramp_s  = float(self.get_parameter("reengage_ramp_s").value)

        # ── Load model ────────────────────────────────────────────────────────
        self.get_logger().info(f"[LateralServo] Loading EgoLanesLite: {model_path}")
        self.sess = _build_session(model_path)
        active = self.sess.get_providers()
        self.get_logger().info(f"[LateralServo] Model loaded | providers={active}")
        if "CUDAExecutionProvider" not in active:
            self.get_logger().warn(
                "[LateralServo] CUDA provider NOT active — running on CPU. "
                "Expect high CPU load under full stack."
            )

        # ── Load overlay ──────────────────────────────────────────────────────
        # Use placeholder dimensions; will re-load when first frame arrives
        self._overlay_path = overlay_path
        self._right_ref_xs = None   # loaded on first frame
        self._frame_w = None
        self._frame_h = None
        self._target_rows = 0       # computed on overlay load (resolution-aware)

        # ── Publishers ────────────────────────────────────────────────────────
        self.pub_cmd = self.create_publisher(Twist, "/lateral_servo_cmd", 10)
        self.pub_status = self.create_publisher(String, "/lateral_servo_status", 10)
        # Offset topic consumed by lka_fusion_node (angular-only correction)
        self.pub_correction = self.create_publisher(
            Twist, "/lateral_servo_correction", 10
        )
        self.get_logger().info(
            "[LateralServo] Publishing /lateral_servo_correction (Twist, angular-only)"
        )

        if self._publish_debug_image:
            self.pub_debug_img = self.create_publisher(
                CompressedImage, "/lateral_servo_debug_image/compressed", 1
            )
            self.get_logger().info(
                f"[LateralServo] Publishing /lateral_servo_debug_image/compressed "
                f"(JPEG q={self._debug_jpeg_q}, every {self._debug_every_n} frames)"
            )
        else:
            self.pub_debug_img = None

        if self._publish_lane_follow and _HAS_LANE_FOLLOW_MSG:
            self.pub_lane = self.create_publisher(LaneFollowing, "/lane_follow_cmd", 10)
            self.get_logger().warn(
                "[LateralServo] publish_lane_follow=true — REPLACE-AI MODE "
                "(conflicts with SUMTN if also running)"
            )
        else:
            self.pub_lane = None
            if self._publish_lane_follow:
                self.get_logger().warn(
                    "[LateralServo] publish_lane_follow requested but cargobot_msgs missing"
                )

        # ── HLC subscription ──────────────────────────────────────────────────
        self._high_cmd = HLC_FWD
        self._turn_exit_t = 0.0          # wall-clock time of last HLC→FWD transition
        self._map_status_last_t = 0.0
        if _HAS_MAP_STATUS_MSG and self._map_status_topic:
            # route_planner_v2 uses default RELIABLE publisher — subscribe with
            # matching QoS (and keep depth 1, only latest HLC is relevant).
            status_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.create_subscription(
                MapStatus, self._map_status_topic,
                self._on_map_status, status_qos,
            )
            self.get_logger().info(
                f"[LateralServo] Subscribed {self._map_status_topic} "
                f"(turn: ang={self._turn_ang_mag:+.3f} rad/s, v={self._turn_lin_speed:.2f} m/s)"
            )
        else:
            self.get_logger().warn(
                "[LateralServo] MapStatus unavailable — HLC turns DISABLED "
                "(install cargobot_msgs or set map_status_topic:='')"
            )

        # ── Camera source ─────────────────────────────────────────────────────
        # Prefer the shared topic published by behaviour_cloning_ros2 — this
        # avoids a second FFmpeg HEVC decode pool (~40% CPU on Xavier NX).
        # If camera_topic is empty, fall back to opening RTSP directly (legacy
        # standalone/dev behaviour).
        self._frame      = None
        self._frame_lock = threading.Lock()
        self._last_frame_t = 0.0
        self._cv_bridge  = CvBridge()

        if cam_topic:
            self._cam_url = None
            cam_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._cam_sub = self.create_subscription(
                Image, cam_topic, self._on_camera_msg, cam_qos
            )
            self.get_logger().info(
                f"[LateralServo] Camera source: topic {cam_topic} (shared with AI)"
            )
        else:
            self._cam_url    = cam_url
            self._cam_sub    = None
            self._cam_thread = threading.Thread(target=self._camera_loop, daemon=True)
            self._cam_thread.start()
            self.get_logger().warn(
                f"[LateralServo] Camera source: direct RTSP {cam_url} "
                "(duplicates HEVC decode — only use for standalone/dev)"
            )

        # ── State ─────────────────────────────────────────────────────────────
        self._err_hist   = deque(maxlen=SMOOTH_WINDOW)
        self._frame_cnt  = 0
        self._det_cnt    = 0
        self._dw_prev    = 0.0                # last published angular_z (for slew limit)
        self._ctrl_dt    = 1.0 / pub_hz       # control tick period (s)

        # ── Timer ─────────────────────────────────────────────────────────────
        self.create_timer(1.0 / pub_hz, self._control_loop)
        self.get_logger().info(
            f"[LateralServo] Started @ {pub_hz:.0f}Hz  "
            f"linear={self.linear_speed}m/s  kp={self.kp}  max_dw={self.max_dw}"
        )

    # ── HLC input ─────────────────────────────────────────────────────────────

    def _on_map_status(self, msg):
        """Cache HLC from route_planner_v2. Record FWD transition for re-engage ramp."""
        new_hlc = int(msg.high_cmd)
        prev = self._high_cmd
        self._high_cmd = new_hlc
        self._map_status_last_t = time.time()
        # Only mark exit-timestamp when leaving an active turn (not FWD→FWD).
        if prev != HLC_FWD and new_hlc == HLC_FWD:
            self._turn_exit_t = time.time()
        if prev != new_hlc:
            self.get_logger().info(
                f"[LateralServo] HLC {prev} → {new_hlc} "
                f"({'LEFT' if new_hlc == HLC_LEFT else 'RIGHT' if new_hlc == HLC_RIGHT else 'FWD'})"
            )

    # ── Camera input ──────────────────────────────────────────────────────────

    def _on_camera_msg(self, msg: Image):
        """Consume shared BGR frame published by behaviour_cloning_ros2."""
        try:
            frame = self._cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(
                f"[Camera] cv_bridge convert failed: {e}",
                throttle_duration_sec=5.0,
            )
            return
        with self._frame_lock:
            self._frame = frame
            self._last_frame_t = time.time()

    def _camera_loop(self):
        while rclpy.ok():
            self.get_logger().info(f"[Camera] Connecting: {self._cam_url}")
            cap = cv2.VideoCapture(self._cam_url)
            if not cap.isOpened():
                self.get_logger().warn("[Camera] Failed to open, retrying...")
                time.sleep(RECONNECT_DELAY)
                continue

            self.get_logger().info("[Camera] Connected")
            while rclpy.ok():
                ret, frame = cap.read()
                if not ret:
                    self.get_logger().warn("[Camera] Frame read failed, reconnecting...")
                    break
                with self._frame_lock:
                    self._frame = frame
                    self._last_frame_t = time.time()

            cap.release()
            time.sleep(RECONNECT_DELAY)

    # ── Control loop ──────────────────────────────────────────────────────────

    def _control_loop(self):
        # ── Get latest frame ─────────────────────────────────────────────────
        with self._frame_lock:
            frame = self._frame
            last_t = self._last_frame_t

        stale = (time.time() - last_t) > FRAME_TIMEOUT if last_t > 0 else True

        cmd = Twist()

        if stale or frame is None:
            # Camera not ready → stop
            self.pub_cmd.publish(cmd)
            if self.debug:
                self.get_logger().warn("[LateralServo] Camera stale → STOP")
            return

        # ── HLC turn branch (bypass vision when route_planner commands a turn) ──
        # Read live so `ros2 param set` tunes magnitudes without restart.
        if self._high_cmd != HLC_FWD:
            ang_mag = float(self.get_parameter("turn_angular_magnitude").value)
            lin_t   = float(self.get_parameter("turn_linear_speed").value)
            # REP-103 / MapStatus: +high_cmd=LEFT → +angular.z ; -high_cmd=RIGHT → -z
            sign = 1.0 if self._high_cmd == HLC_LEFT else -1.0
            angular_z = sign * ang_mag
            linear_x  = lin_t
            # Slew-limit even in turn mode so engaging a turn from 0 isn't a snap.
            dw_rate_t = float(self.get_parameter("max_dw_rate").value)
            if dw_rate_t > 0.0:
                max_step = dw_rate_t * self._ctrl_dt
                angular_z = float(np.clip(
                    angular_z,
                    self._dw_prev - max_step,
                    self._dw_prev + max_step,
                ))
            self._dw_prev = angular_z
            # Reset err history — on return to FWD we want a clean vision start.
            self._err_hist.clear()

            cmd.linear.x  = linear_x
            cmd.angular.z = angular_z
            self.pub_cmd.publish(cmd)

            corr = Twist(); corr.angular.z = angular_z
            self.pub_correction.publish(corr)

            if self.pub_lane is not None:
                lf = LaneFollowing()
                lf.header.stamp = self.get_clock().now().to_msg()
                lf.lane_follow_ready  = 1
                lf.enable_lane_follow = 1
                lf.lane_follow_vel.linear.x  = linear_x
                lf.lane_follow_vel.angular.z = angular_z
                lf.model_name = "LKA+HLC_turn"
                self.pub_lane.publish(lf)

            side = "LEFT" if self._high_cmd == HLC_LEFT else "RIGHT"
            status = (f"TURN_{side} hlc={self._high_cmd} "
                      f"dw={angular_z:+.3f} v={linear_x:.2f}")
            self.pub_status.publish(String(data=status))
            if self._frame_cnt % 15 == 0:
                self.get_logger().info(f"[LateralServo] {status}")
            self._frame_cnt += 1
            return

        # ── Lazy load overlay once frame dimensions are known ─────────────────
        h, w = frame.shape[:2]
        if self._right_ref_xs is None or self._frame_w != w or self._frame_h != h:
            self.get_logger().info(
                f"[LateralServo] Loading overlay for {w}×{h}: {self._overlay_path}"
            )
            try:
                self._right_ref_xs, valid = _load_overlay(self._overlay_path, w, h)
                self._frame_w, self._frame_h = w, h
                self._target_rows = _scannable_rows(self._right_ref_xs, w, h)
                self.get_logger().info(
                    f"[LateralServo] Overlay loaded, {valid}/{h} ref rows, "
                    f"target_rows={self._target_rows} (frame {w}x{h})"
                )
            except Exception as e:
                self.get_logger().error(f"[LateralServo] Overlay load failed: {e}")
                return

        # ── Inference ────────────────────────────────────────────────────────
        try:
            probs = _infer(self.sess, frame)
        except Exception as e:
            self.get_logger().error(f"[LateralServo] Inference error: {e}")
            return

        # ── Error computation ─────────────────────────────────────────────────
        err_px, err_norm, n_rows, err_near, err_mid, err_far = _compute_error(
            probs, self._right_ref_xs, w, h
        )

        # Lateral bias: shift equilibrium closer to the right kerb. Read live
        # so `ros2 param set` tunes without a node restart. Applied uniformly
        # across whole-image + band medians so debug logs stay self-consistent
        # (err_px=0 ⇔ at target, regardless of bias).
        if n_rows > 0:
            bias_px = float(self.get_parameter("right_edge_bias_px").value)
            if bias_px != 0.0:
                err_px   += bias_px
                err_near += bias_px
                err_mid  += bias_px
                err_far  += bias_px
                err_norm  = float(np.clip(err_px / (w / 4.0), -1.0, 1.0))

        self._frame_cnt += 1
        if n_rows > 0:
            self._det_cnt += 1

        # ── Smoothing ────────────────────────────────────────────────────────
        if n_rows > 0:
            self._err_hist.append(err_norm)
        elif len(self._err_hist) == 0:
            self._err_hist.append(0.0)

        smoothed = float(np.mean(self._err_hist))

        # ── P-controller ─────────────────────────────────────────────────────
        # err_px = median(rx - refs) in frame pixels:
        #   err > 0 → detected right-lane xuất hiện PHẢI hơn reference
        #              → robot đang ở bên TRÁI của vị trí lý tưởng
        #              → cần quẹo PHẢI (REP-103: angular.z < 0)
        #   err < 0 → đối xứng: quẹo TRÁI (angular.z > 0)
        # Hence output sign = -kp * err_norm. Validated closed-loop 2026-04-23:
        # prior (+kp) configuration drove err monotonically away from 0.
        deadband = float(self.get_parameter("err_deadband_norm").value)
        if deadband > 0.0 and abs(smoothed) < deadband:
            eff = 0.0                         # inside dead-zone: no correction
        elif deadband > 0.0:
            # Continuous exit: shift by deadband so output is 0 at the boundary.
            eff = float(np.sign(smoothed)) * (abs(smoothed) - deadband)
        else:
            eff = smoothed
        angular_z = float(np.clip(-self.kp * eff, -self.max_dw, self.max_dw))

        # Post-turn re-engage ramp: scale controller output from 0→1 over
        # reengage_ramp_s after HLC returned to FWD. Avoids a yaw snap when the
        # vision P-controller wakes up with a non-zero err the instant the turn
        # ends. ramp≤0 disables.
        if self._reengage_ramp_s > 0.0 and self._turn_exit_t > 0.0:
            dt_exit = time.time() - self._turn_exit_t
            if dt_exit < self._reengage_ramp_s:
                angular_z *= dt_exit / self._reengage_ramp_s

        # Slew-rate limit: cap per-tick change in angular_z to smooth steering
        # transitions. dw_rate ≤ 0 → disabled.
        dw_rate = float(self.get_parameter("max_dw_rate").value)
        if dw_rate > 0.0:
            max_step = dw_rate * self._ctrl_dt
            angular_z = float(np.clip(
                angular_z,
                self._dw_prev - max_step,
                self._dw_prev + max_step,
            ))
        self._dw_prev = angular_z

        cmd.linear.x  = self.linear_speed
        cmd.angular.z = angular_z
        self.pub_cmd.publish(cmd)

        # ── Correction topic for lka_fusion_node (angular-only) ──────────────
        corr = Twist()
        corr.angular.z = angular_z
        self.pub_correction.publish(corr)

        # ── LaneFollowing msg (standalone/replace-AI mode only) ──────────────
        if self.pub_lane is not None:
            lf = LaneFollowing()
            lf.header.stamp = self.get_clock().now().to_msg()
            lf.lane_follow_ready  = 1
            lf.enable_lane_follow = 1
            lf.lane_follow_vel.linear.x  = self.linear_speed
            lf.lane_follow_vel.angular.z = angular_z
            lf.model_name = "EgoLanesLite+Overlay"
            self.pub_lane.publish(lf)

        # ── Status string ─────────────────────────────────────────────────────
        # sat=1 when P-controller hits its own clip → signal is a bang-bang
        # rail with no residual information (fusion saturation_threshold
        # should mute it). Threshold 0.95 to tolerate fp rounding at max_dw.
        sat = int(abs(angular_z) >= 0.95 * self.max_dw)
        if n_rows > 0:
            det_rate = self._det_cnt / max(self._frame_cnt, 1) * 100
            status = (
                f"err_px={err_px:+.0f} err_norm={smoothed:+.3f} "
                f"dw={angular_z:+.3f} sat={sat} v={self.linear_speed:.1f} "
                f"rows={n_rows} target={self._target_rows} det={det_rate:.0f}% "
                f"err_near={err_near:+.0f} err_mid={err_mid:+.0f} err_far={err_far:+.0f}"
            )
        else:
            status = f"NO_DETECTION target={self._target_rows} sat={sat}"
        self.pub_status.publish(String(data=status))

        if self.debug:
            self.get_logger().info(f"[LateralServo] {status}")

        # ── Debug image (throttled) ───────────────────────────────────────────
        if (self.pub_debug_img is not None
                and (self._frame_cnt % self._debug_every_n) == 0):
            try:
                vis = self._draw_debug(
                    frame, probs, err_px, err_norm, angular_z,
                    n_rows, sat, err_near, err_mid, err_far,
                )
                ok, buf = cv2.imencode(
                    ".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, self._debug_jpeg_q]
                )
                if ok:
                    img_msg = CompressedImage()
                    img_msg.header.stamp = self.get_clock().now().to_msg()
                    img_msg.format = "jpeg"
                    img_msg.data = buf.tobytes()
                    self.pub_debug_img.publish(img_msg)
            except Exception as e:
                self.get_logger().warn(
                    f"[LateralServo] debug_image publish failed: {e}",
                    throttle_duration_sec=5.0,
                )

        # ── Periodic log ──────────────────────────────────────────────────────
        if self._frame_cnt % 30 == 0:
            det_rate = self._det_cnt / max(self._frame_cnt, 1) * 100
            self.get_logger().info(
                f"[LateralServo] frame={self._frame_cnt}  "
                f"err_px={err_px:+.0f}  err_norm={smoothed:+.3f}  "
                f"dw={angular_z:+.3f}rad/s  v={self.linear_speed:.1f}m/s  "
                f"det={det_rate:.0f}%"
            )


    # ── Debug visualization ───────────────────────────────────────────────────

    def _draw_debug(self, frame, probs, err_px, err_norm, angular_z,
                    n_rows, sat, err_near, err_mid, err_far):
        """Overlay EgoLanesLite mask + right_ref + band lines + HUD on frame."""
        vis = frame.copy()
        h, w = vis.shape[:2]

        # Right-lane mask in red (tinted, not replaced, so lane texture stays).
        mask = (probs[CH_RIGHT] > LANE_THRESH).astype(np.uint8) * 255
        mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
        red = np.zeros_like(vis); red[:, :, 2] = 255
        where = mask > 0
        vis[where] = cv2.addWeighted(vis, 0.4, red, 0.6, 0)[where]

        # Overlay right_ref (outer green boundary) — 30cm-from-wheel target.
        if self._right_ref_xs is not None:
            for r in range(0, h, 2):
                x = int(self._right_ref_xs[r])
                if x >= 0:
                    cv2.circle(vis, (x, r), 1, (0, 255, 0), -1)

        # Band separators (rough thirds of ROI in orig coords).
        row0 = int(MODEL_H * ROW_START_FRAC)
        row1 = int(MODEL_H * ROW_END_FRAC)
        sy = h / MODEL_H
        ro0 = int(row0 * sy)
        ro1 = int(row1 * sy)
        bot_start = int(h * 0.55)
        ro0 = max(ro0, bot_start)
        span = max(ro1 - ro0, 1)
        t1 = ro0 + span // 3
        t2 = ro0 + (2 * span) // 3
        cv2.line(vis, (0, ro0), (w, ro0), (120, 120, 120), 1)
        cv2.line(vis, (0, t1), (w, t1), (255, 255, 0), 1)
        cv2.line(vis, (0, t2), (w, t2), (255, 255, 0), 1)
        cv2.line(vis, (0, ro1), (w, ro1), (120, 120, 120), 1)
        cv2.putText(vis, "far",  (w - 55, (ro0 + t1) // 2 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
        cv2.putText(vis, "mid",  (w - 55, (t1 + t2) // 2 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
        cv2.putText(vis, "near", (w - 55, (t2 + ro1) // 2 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)

        # HUD
        cv2.rectangle(vis, (5, 5), (310, 100), (0, 0, 0), -1)
        cv2.putText(vis,
                    f"err_px={err_px:+.0f} norm={err_norm:+.3f} dw={angular_z:+.3f}",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(vis,
                    f"near={err_near:+.0f} mid={err_mid:+.0f} far={err_far:+.0f}",
                    (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(vis,
                    f"rows={n_rows}/{self._target_rows} sat={sat} kp={self.kp}",
                    (10, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        if n_rows == 0:
            cv2.putText(vis, "NO_DETECTION", (w // 2 - 100, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        return vis


def main(args=None):
    rclpy.init(args=args)
    node = LateralServoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish stop before exit
        stop = Twist()
        node.pub_cmd.publish(stop)
        node.get_logger().info("[LateralServo] Stopped — cmd_vel zeroed")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
