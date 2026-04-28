#!/usr/bin/env python3
"""
semantic_safety_node.py — Camera-only Semantic Safety Layer

Hoàn toàn độc lập với LiDAR. Detect person/vehicle từ RTSP camera.
Publishes /semantic_speed_limit (std_msgs/Float32, m/s).

Architecture:
  RTSP frame grab (thread) → ONNX YOLOv8n inference (+ HOG fallback)
  → zone calculation → asymmetric smoothing → publish @ 10Hz

Speed zones (dựa trên bbox area / frame area — proxy distance):
  CLEAR      : no detection                   → max_speed  (3.5 m/s)
  REACT      : bbox_ratio > AREA_REACT (far)  → 2.5 m/s
  SLOW       : bbox_ratio > AREA_SLOW         → 1.0 m/s
  CRAWL      : bbox_ratio > AREA_CRAWL        → 0.3 m/s
  STOP       : bbox_ratio > AREA_STOP         → 0.0 m/s

Fail-safe behavior:
  - Camera stale (>2s)  → publish max_speed (safety node sonar still active)
  - ONNX not found      → fallback to OpenCV HOG (no model file needed)
  - Inference error     → skip frame, keep last limit

ROS2 params:
  camera_url     : rtsp://192.168.1.120:5005/routecam
  model_path     : /tmp/yolov8n.onnx
  publish_hz     : 10.0
  max_speed      : 3.5
  confidence_thr : 0.40
  use_cuda       : false
  debug_print    : false
  camera_id      : auto  (which robot camera: auto=try .120-.124)
"""

import threading
import time
import os
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Float32, String

# ─── Constants ─────────────────────────────────────────────────────────────────

MAX_SPEED_DEFAULT = 3.5   # m/s — must match k_safety

# Bbox area / frame area thresholds (tunable via ROS params)
AREA_REACT  = 0.005   # tiny  → person ~5-8m away
AREA_SLOW   = 0.025   # small → person ~3-5m away
AREA_CRAWL  = 0.07    # medium→ person ~1-3m away
AREA_STOP   = 0.18    # large → person <1m away

SPEED_REACT  = 2.5
SPEED_SLOW   = 1.0
SPEED_CRAWL  = 0.3
SPEED_STOP   = 0.0

# Target classes to detect (COCO IDs)
DANGER_CLASSES = {
    0: "person",
    1: "bicycle",
    2: "car",
    3: "motorcycle",
    5: "bus",
    7: "truck",
}

# Asymmetric smoothing: limit drops fast (danger), recovers slowly
FAST_DROP_RATE  = 2.0   # m/s per second (react to new danger)
SLOW_RISE_RATE  = 0.5   # m/s per second (release limit cautiously)

# Camera reconnect
RECONNECT_DELAY = 2.0   # s
FRAME_TIMEOUT   = 3.0   # s before treating camera as stale

# Inference resize
INFER_W, INFER_H = 640, 640


# ─── YOLOv8n ONNX inference ────────────────────────────────────────────────────

class YOLOv8Detector:
    """
    Lightweight YOLOv8n ONNX wrapper.
    Model can be obtained:  python3 -c "from ultralytics import YOLO; YOLO('yolov8n.pt').export(format='onnx')"
    Or download:            wget -q -O /tmp/yolov8n.onnx https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.onnx
    """

    def __init__(self, model_path: str, confidence: float = 0.4, use_cuda: bool = False):
        import onnxruntime as ort
        providers = []
        if use_cuda:
            providers.append('CUDAExecutionProvider')
        providers.append('CPUExecutionProvider')
        self.session = ort.InferenceSession(model_path, providers=providers)
        self.input_name = self.session.get_inputs()[0].name
        self.confidence = confidence
        self._available = True

    def detect(self, frame_bgr: np.ndarray) -> list:
        """
        Returns list of (class_id, confidence, x1, y1, x2, y2) in pixel coords of original frame.
        """
        h, w = frame_bgr.shape[:2]

        # Preprocess
        img = cv2.resize(frame_bgr, (INFER_W, INFER_H))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img = img.astype(np.float32) / 255.0
        img = np.transpose(img, (2, 0, 1))
        img = np.expand_dims(img, 0)

        # Inference
        outputs = self.session.run(None, {self.input_name: img})
        # YOLOv8 output: [1, 84, 8400] → 84 = 4(xywh) + 80(classes)
        preds = outputs[0][0].T  # (8400, 84)

        detections = []
        for pred in preds:
            scores = pred[4:]
            cls_id = int(np.argmax(scores))
            score = float(scores[cls_id])
            if score < self.confidence:
                continue
            if cls_id not in DANGER_CLASSES:
                continue
            # xywh (normalized to 640x640) → pixel coords of original
            cx, cy, bw, bh = pred[0], pred[1], pred[2], pred[3]
            x1 = int((cx - bw / 2) / INFER_W * w)
            y1 = int((cy - bh / 2) / INFER_H * h)
            x2 = int((cx + bw / 2) / INFER_W * w)
            y2 = int((cy + bh / 2) / INFER_H * h)
            detections.append((cls_id, score, x1, y1, x2, y2))

        return detections


# ─── HOG person detector (fallback — no model file needed) ────────────────────

class HOGDetector:
    """Built-in OpenCV HOG+SVM person detector. No external files required."""

    def __init__(self, confidence: float = 0.4):
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._scale = 0.5   # resize to 50% for speed
        self._available = True

    def detect(self, frame_bgr: np.ndarray) -> list:
        h, w = frame_bgr.shape[:2]
        small = cv2.resize(frame_bgr, (int(w * self._scale), int(h * self._scale)))
        rects, weights = self.hog.detectMultiScale(
            small,
            winStride=(8, 8),
            padding=(4, 4),
            scale=1.05,
            useMeanshiftGrouping=False,
        )
        detections = []
        if len(rects) > 0:
            for (x, y, bw, bh), weight in zip(rects, weights):
                # Scale back to original resolution
                x1 = int(x / self._scale)
                y1 = int(y / self._scale)
                x2 = int((x + bw) / self._scale)
                y2 = int((y + bh) / self._scale)
                detections.append((0, float(weight), x1, y1, x2, y2))
        return detections


# ─── Camera grabber (background thread) ───────────────────────────────────────

class RTSPGrabber:
    """
    Non-blocking RTSP frame grabber in background thread.
    Always provides the latest frame; handles reconnects automatically.
    """

    def __init__(self, url: str):
        self.url = url
        self._frame = None
        self._stamp = 0.0
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while self._running:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                time.sleep(RECONNECT_DELAY)
                continue
            # Reduce buffer to get fresh frames
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while self._running:
                ret, frame = cap.read()
                if not ret:
                    break
                with self._lock:
                    self._frame = frame
                    self._stamp = time.time()
            cap.release()
            time.sleep(RECONNECT_DELAY)

    def get(self):
        """Returns (frame, age_seconds). frame=None if never received."""
        with self._lock:
            age = time.time() - self._stamp if self._stamp > 0 else 9999.0
            return (self._frame.copy() if self._frame is not None else None), age

    def stop(self):
        self._running = False


# ─── Speed limit calculator ────────────────────────────────────────────────────

def detections_to_speed_limit(detections: list, frame_w: int, frame_h: int,
                               max_speed: float) -> tuple:
    """
    Maps list of detections → (speed_limit, label, best_detection).
    Uses largest bbox area ratio as proxy for closest distance.
    Only objects in the forward FOV (center 80% of frame width) are counted.
    """
    if not detections:
        return max_speed, "clear", None

    frame_area = frame_w * frame_h
    fov_left   = frame_w * 0.10   # ignore edges
    fov_right  = frame_w * 0.90

    best_ratio = 0.0
    best_det   = None

    for det in detections:
        cls_id, conf, x1, y1, x2, y2 = det
        cx = (x1 + x2) / 2
        # Only consider objects in forward FOV
        if cx < fov_left or cx > fov_right:
            continue
        bw = max(x2 - x1, 0)
        bh = max(y2 - y1, 0)
        ratio = (bw * bh) / frame_area
        if ratio > best_ratio:
            best_ratio = ratio
            best_det = det

    if best_det is None:
        return max_speed, "clear_fov", None

    if best_ratio > AREA_STOP:
        return SPEED_STOP,  "STOP",  best_det
    if best_ratio > AREA_CRAWL:
        return SPEED_CRAWL, "CRAWL", best_det
    if best_ratio > AREA_SLOW:
        return SPEED_SLOW,  "SLOW",  best_det
    if best_ratio > AREA_REACT:
        return SPEED_REACT, "REACT", best_det

    return max_speed, "clear", None


# ─── Asymmetric smoothing ──────────────────────────────────────────────────────

class AsymmetricSpeedLimiter:
    """
    Speed limit drops at FAST_DROP_RATE m/s/s (react fast to danger).
    Speed limit rises at SLOW_RISE_RATE m/s/s (recover cautiously).
    """

    def __init__(self, initial: float, max_speed: float):
        self._current = initial
        self._max = max_speed
        self._last_t = time.time()

    def update(self, target: float) -> float:
        now = time.time()
        dt = min(now - self._last_t, 0.5)   # cap dt to avoid big jump after pause
        self._last_t = now

        if target < self._current:
            # Danger: drop fast
            self._current = max(target, self._current - FAST_DROP_RATE * dt)
        else:
            # Clearing: rise slowly
            self._current = min(target, self._current + SLOW_RISE_RATE * dt)

        return float(np.clip(self._current, 0.0, self._max))


# ─── ROS2 Node ─────────────────────────────────────────────────────────────────

class SemanticSafetyNode(Node):

    def __init__(self):
        super().__init__('semantic_safety')

        # ── Parameters ──────────────────────────────────────────────────────
        self.declare_parameter('camera_url',     'rtsp://192.168.1.120:5005/routecam')
        self.declare_parameter('model_path',     '/tmp/yolov8n.onnx')
        self.declare_parameter('publish_hz',     10.0)
        self.declare_parameter('max_speed',      MAX_SPEED_DEFAULT)
        self.declare_parameter('confidence_thr', 0.40)
        self.declare_parameter('use_cuda',       False)
        self.declare_parameter('debug_print',    False)

        self._camera_url  = self.get_parameter('camera_url').value
        self._model_path  = self.get_parameter('model_path').value
        self._hz          = self.get_parameter('publish_hz').value
        self._max_speed   = self.get_parameter('max_speed').value
        self._conf        = self.get_parameter('confidence_thr').value
        self._use_cuda    = self.get_parameter('use_cuda').value
        self._debug       = self.get_parameter('debug_print').value

        # ── Publisher ────────────────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self._pub_limit  = self.create_publisher(Float32, '/semantic_speed_limit', qos)
        self._pub_status = self.create_publisher(String,  '/semantic_safety_status', 10)

        # ── Detector: ONNX → fallback HOG ───────────────────────────────────
        self._detector = self._load_detector()

        # ── Camera grabber ───────────────────────────────────────────────────
        self._grabber = RTSPGrabber(self._camera_url)
        self.get_logger().info(f'Camera: {self._camera_url}')

        # ── Speed limiter ────────────────────────────────────────────────────
        self._limiter = AsymmetricSpeedLimiter(self._max_speed, self._max_speed)

        # ── Inference timer ──────────────────────────────────────────────────
        self.create_timer(1.0 / self._hz, self._infer_tick)
        self.get_logger().info(
            f'SemanticSafety started @ {self._hz}Hz | '
            f'detector={type(self._detector).__name__}'
        )

    # ── Detector loader ──────────────────────────────────────────────────────

    def _load_detector(self):
        if os.path.isfile(self._model_path):
            try:
                det = YOLOv8Detector(self._model_path, self._conf, self._use_cuda)
                self.get_logger().info(f'ONNX YOLOv8n loaded: {self._model_path}')
                return det
            except Exception as e:
                self.get_logger().warn(f'ONNX load failed ({e}), falling back to HOG')
        else:
            self.get_logger().warn(
                f'Model not found at {self._model_path}. '
                f'Using HOG fallback. Run setup_semantic_model.sh to get YOLOv8n.'
            )
        return HOGDetector(self._conf)

    # ── Main inference tick ──────────────────────────────────────────────────

    def _infer_tick(self):
        frame, age = self._grabber.get()

        # Camera stale / disconnected
        if frame is None or age > FRAME_TIMEOUT:
            limit = self._limiter.update(self._max_speed)
            self._publish(limit, f'camera_stale_{age:.1f}s')
            if age > FRAME_TIMEOUT:
                self.get_logger().warn(f'Camera stale {age:.1f}s — releasing speed limit',
                                       throttle_duration_sec=5.0)
            return

        # Run detection
        try:
            detections = self._detector.detect(frame)
        except Exception as e:
            self.get_logger().error(f'Detection error: {e}', throttle_duration_sec=5.0)
            limit = self._limiter.update(self._max_speed)
            self._publish(limit, 'infer_error')
            return

        h, w = frame.shape[:2]
        raw_limit, label, best = detections_to_speed_limit(detections, w, h, self._max_speed)
        smooth_limit = self._limiter.update(raw_limit)

        self._publish(smooth_limit, label)

        if self._debug and best is not None:
            cls_id, conf, x1, y1, x2, y2 = best
            cls_name = DANGER_CLASSES.get(cls_id, f'cls{cls_id}')
            area_ratio = ((x2-x1)*(y2-y1)) / (w*h)
            self.get_logger().info(
                f'[{label}] {cls_name} conf={conf:.2f} area={area_ratio:.3f} '
                f'→ raw={raw_limit:.1f} smooth={smooth_limit:.1f} m/s'
            )

    def _publish(self, limit: float, label: str):
        msg = Float32()
        msg.data = float(limit)
        self._pub_limit.publish(msg)

        status = String()
        status.data = f'{label}:{limit:.2f}'
        self._pub_status.publish(status)

    def destroy_node(self):
        self._grabber.stop()
        super().destroy_node()


# ─── Main ──────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = SemanticSafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
