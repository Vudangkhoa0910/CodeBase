#!/usr/bin/env python3
"""
semantic_safety_offline.py — Offline Semantic Safety Demo

Chạy trên video đã record từ robot, simulate toàn bộ
semantic safety pipeline mà KHÔNG cần ROS, KHÔNG cần robot.

Pipeline:
  Video(s) → YOLOv8n detect → Zone classify → Virtual distance
           → Safety decision → Annotated output video

Architecture: camera nhận diện → đưa ra quyết định xử lý → kết hợp thuật toán
                                                              ↓
                                                    (tương lai: LLM/VLM semantic)

Speed zones (từ bbox area ratio):
  CLEAR  : không có obstacle nguy hiểm  → max_speed
  REACT  : object nhỏ (xa)              → 2.5 m/s
  SLOW   : object vừa                   → 1.0 m/s
  CRAWL  : object lớn (gần)             → 0.3 m/s
  STOP   : object rất lớn (<1m)         → 0.0 m/s

Virtual Distance Injection:
  - person  → tăng mức nguy hiểm (virtual_d < lidar_d)
  - car đỗ  → giảm mức nguy hiểm (virtual_d > lidar_d = pass thru)
  - road    → clear boost

Usage:
  # Chạy trên thư mục session:
  python3 semantic_safety_offline.py --session ~/Working/AutoPilot/results/drive_session_02

  # Chỉ camera front:
  python3 semantic_safety_offline.py --video camera_front.mp4 --name front

  # Skip model download (dùng HOG fallback):
  python3 semantic_safety_offline.py --session ... --no-model

  # Output FPS cao hơn (skip frames):
  python3 semantic_safety_offline.py --session ... --skip 2

Output:
  <session>/output/  → annotated videos + summary CSV
"""

import argparse
import csv
import os
import sys
import time
from pathlib import Path
from collections import deque

import cv2
import math
import numpy as np

# ─── Constants ────────────────────────────────────────────────────────────────

MAX_SPEED = 3.5   # m/s robot max

# Danger classes (COCO)
DANGER_CLASSES = {
    0: "person",
    1: "bicycle",
    2: "car",
    3: "motorcycle",
    5: "bus",
    7: "truck",
}

# Bbox area/frame area thresholds
AREA_REACT  = 0.004
AREA_SLOW   = 0.02
AREA_CRAWL  = 0.06
AREA_STOP   = 0.16

# Speed limits per zone
SPEED_MAP = {
    "CLEAR": MAX_SPEED,
    "REACT": 2.5,
    "SLOW":  1.0,
    "CRAWL": 0.3,
    "STOP":  0.0,
}

# Colors BGR
ZONE_COLOR = {
    "CLEAR": (50, 200, 50),
    "REACT": (50, 200, 200),
    "SLOW":  (50, 130, 255),
    "CRAWL": (30, 60, 255),
    "STOP":  (0, 0, 220),
}

CLASS_COLOR = {
    "person":     (0, 80, 255),
    "bicycle":    (0, 180, 255),
    "car":        (200, 200, 50),
    "motorcycle": (255, 100, 0),
    "bus":        (200, 50, 200),
    "truck":      (180, 50, 50),
}

# Asymmetric smoothing
FAST_DROP = 2.5   # m/s per second (danger → slow fast)
SLOW_RISE = 0.4   # m/s per second (clear → recover slow)

# Robot physical dimensions (matches k_safety codebase)
ROBOT_WIDTH      = 0.70   # m — wheel track width
SAFETY_MARGIN    = 0.30   # m — buffer each side (green zone in overlay)
CORRIDOR_HALF    = ROBOT_WIDTH / 2 + SAFETY_MARGIN   # = 0.65m

# Camera projection defaults (front fisheye 1920×1080, mounted ~1m high, ~10° down-tilt)
# Tuned so the corridor trapezoid matches the provided overlay image:
#   bottom of image  = ~1m in front of robot  → wide
#   horizon line     = ~8m in front of robot  → converges
CAM_HORIZON_NORM = 0.44   # row fraction where ground meets sky
CAM_NEAR_NORM    = 0.96   # row fraction = near-field (robot front bumper)
CAM_NEAR_DIST    = 1.0    # m distance at near row
CAM_FAR_DIST     = 8.0    # m distance at horizon
CAM_FOV_DEG      = 95.0   # horizontal FOV estimate for front fisheye

# Corridor overlap thresholds — how much of bbox must be in corridor to trigger
OVERLAP_IGNORE   = 0.08   # < 8%  → outside our path, ignore
OVERLAP_PARTIAL  = 0.35   # 8-35% → partly in path, downgrade zone by 1 level
OVERLAP_FULL     = 0.60   # >35%  → in our path, full response

# ─── Area-ratio thresholds for zone classification ────────────────────────
# Không dùng khoảng cách tuyệt đối — dùng bbox area ratio thay thế.
# Con người nhận biết "gần" qua kích thước tương đối trên màn hình.
# Calibrated với camera fov=60°, mount h=0.6m, 1920×1080:
#   person 1.7m cao, 0.5m rộng tại 0.8m  → area ≈  0.8% (STOP)
#   person tại 2m                          → area ≈  1.4% (CRAWL)
#   person tại 4m                          → area ≈  0.4% (SLOW)
#   person tại 8m                          → area ≈  0.1% (REACT)
AREA_STOP   = 0.008   # ≥ 0.8% → STOP   (rất gần, chiếm nhiều frame)
AREA_CRAWL  = 0.004   # ≥ 0.4% → CRAWL
AREA_SLOW   = 0.002   # ≥ 0.2% → SLOW
AREA_REACT  = 0.0005  # ≥ 0.05%→ REACT  (nhỏ nhưng trong corridor)

# ─── Camera Intrinsics (ground-plane distance LUT) ───────────────────────
# Calibrated from camera_safety_v2.py (same camera as bulldog_overlay.png)
CAM_REAL_HEIGHT_M  = 0.60   # m   — camera mount height above ground
CAM_REAL_PITCH_DEG = -5.0   # deg — slight downward tilt
CAM_REAL_FOV_H_DEG = 60.0   # deg — horizontal FOV of actual camera

# Overlay distance calibration (from gray lines analysis):
#   gray line at 31.4% image height  = 4.0 m  (SLOW threshold)
#   gray line at 79.3% image height  = 2.0 m  (CRAWL threshold)
OVERLAY_DIST_MARKERS = [
    (0.793, 2.0),   # (row_fraction, real_dist_m)  near line
    (0.314, 4.0),   # far line
]

# Default overlay path (relative to this script's repo root)
_SCRIPT_DIR = Path(__file__).parent
BULLDOG_OVERLAY_DEFAULT = str(_SCRIPT_DIR.parent.parent.parent / "bulldog_overlay.png")

# ─── Virtual Distance Policy ──────────────────────────────────────────────────

def virtual_distance(class_name: str, bbox_area_ratio: float) -> float:
    """
    Mô phỏng virtual distance injection (không cần LiDAR thật).
    
    Returns 0.0–4.5 m — giá trị thấp = robot cần chậm lại
    Đây là giá trị sẽ được inject vào motion_control thay cho raw LiDAR.
    """
    # Ước tính rough distance từ bbox size
    # person 1.7m cao, 0.5m rộng → chiếm ~15% chiều cao frame ở 3m
    # Dùng sqrt(area_ratio) ~ proportional to 1/distance
    if bbox_area_ratio <= 0:
        return 4.5
    rough_dist = 0.35 / (bbox_area_ratio ** 0.55)  # empirical calibration
    rough_dist = max(0.3, min(5.0, rough_dist))

    if class_name == "person":
        # Most conservative: pedestrian safety priority
        if rough_dist < 1.5:
            return max(0.3, rough_dist * 0.4)   # amplify danger ×2.5
        elif rough_dist < 3.5:
            return max(0.8, rough_dist * 0.65)  # amplify danger ×1.5
        else:
            return max(1.5, rough_dist * 0.8)   # gentle slow

    elif class_name in ("bicycle", "motorcycle"):
        if rough_dist < 2.0:
            return max(0.5, rough_dist * 0.55)
        else:
            return max(1.2, rough_dist * 0.75)

    elif class_name == "car":
        # Cars are usually parked near this environment → treat less aggressively
        # Motion detection would refine this further
        return min(4.5, rough_dist * 1.1)  # slight override (parked car)

    elif class_name in ("bus", "truck"):
        return max(0.8, rough_dist * 0.7)

    return rough_dist  # default: use estimated distance

# ─── Detection Backend ────────────────────────────────────────────────────────

class YOLOv8Detector:
    """YOLOv8n ONNX detector — nhẹ nhất, không cần ultralytics."""

    MODEL_URL = "https://github.com/ultralytics/assets/releases/download/v0.0.0/yolov8n.onnx"
    INPUT_SIZE = 640

    def __init__(self, model_path: str, conf_thr: float = 0.35):
        self.conf_thr = conf_thr
        self._net = None

        if os.path.exists(model_path):
            print(f"[YOLO] Loading {model_path} ...")
            self._net = cv2.dnn.readNetFromONNX(model_path)
            print(f"[YOLO] Loaded OK — backend: {cv2.dnn.DNN_BACKEND_DEFAULT}")
        else:
            print(f"[YOLO] Model not found at {model_path}")
            print(f"[YOLO] Download: wget -O {model_path} {self.MODEL_URL}")
            self._net = None

    @property
    def available(self) -> bool:
        return self._net is not None

    def detect(self, frame: np.ndarray):
        """Returns list of (class_id, class_name, confidence, x1, y1, x2, y2)"""
        if self._net is None:
            return []

        h, w = frame.shape[:2]
        blob = cv2.dnn.blobFromImage(frame, 1/255.0, (self.INPUT_SIZE, self.INPUT_SIZE),
                                      swapRB=True, crop=False)
        self._net.setInput(blob)
        outputs = self._net.forward()

        # YOLOv8n ONNX output: [1, 84, 8400] → transpose to [8400, 84]
        preds = outputs[0].T  # [8400, 84]

        results = []
        for pred in preds:
            class_scores = pred[4:]
            class_id = int(np.argmax(class_scores))
            conf = float(class_scores[class_id])

            if conf < self.conf_thr:
                continue
            if class_id not in DANGER_CLASSES:
                continue

            # Convert center xywh (normalized) → pixel xyxy
            cx, cy, bw, bh = pred[:4]
            cx_px = cx / self.INPUT_SIZE * w
            cy_px = cy / self.INPUT_SIZE * h
            bw_px = bw / self.INPUT_SIZE * w
            bh_px = bh / self.INPUT_SIZE * h

            x1 = int(cx_px - bw_px / 2)
            y1 = int(cy_px - bh_px / 2)
            x2 = int(cx_px + bw_px / 2)
            y2 = int(cy_px + bh_px / 2)

            results.append((class_id, DANGER_CLASSES[class_id], conf, x1, y1, x2, y2))

        # NMS
        if not results:
            return []
        boxes = [[r[3], r[4], r[5]-r[3], r[6]-r[4]] for r in results]
        confs = [r[2] for r in results]
        idxs  = cv2.dnn.NMSBoxes(boxes, confs, self.conf_thr, 0.45)
        if len(idxs) == 0:
            return []
        return [results[i] for i in idxs.flatten()]


class HOGDetector:
    """Fallback: OpenCV HOG người đi bộ — không cần model file."""

    def __init__(self):
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        print("[HOG] Using HOG fallback detector (person only)")

    @property
    def available(self) -> bool:
        return True

    def detect(self, frame: np.ndarray):
        small = cv2.resize(frame, (320, 180))
        sx = frame.shape[1] / 320
        sy = frame.shape[0] / 180
        rects, weights = self._hog.detectMultiScale(small, winStride=(8,8),
                                                     padding=(4,4), scale=1.05)
        results = []
        for (x, y, w, h), conf in zip(rects, weights):
            x1 = int(x * sx); y1 = int(y * sy)
            x2 = int((x+w) * sx); y2 = int((y+h) * sy)
            results.append((0, "person", float(conf), x1, y1, x2, y2))
        return results

# ─── Temporal Observation Tracker ────────────────────────────────────────────
#
# Thay vì đo khoảng cách tuyệt đối (không tin cậy với monocular camera),
# tracker theo dõi 4 tín hiệu ảnh giống như con người lái xe:
#
#   1. bbox_area_ratio         → proxy "độ gần" (không cần meter)
#   2. d(area)/dt (area_rate)  → đang đến gần hay đứng yên / đi ra?
#   3. corridor_overlap        → thẳng trước mặt hay sát mép?
#   4. frames_confirmed        → thật sự tồn tại hay chỉ detect noise 1 frame?
#
# Confidence tích lũy theo thời gian → State:
#   OBSERVE  (conf < 0.30) : thấy nhưng chưa chắc → log, không làm gì
#   CAUTION  (conf 0.3-0.65): đã confirm → giảm zone 1 level, nhả ga nhẹ
#   REACT    (conf > 0.65) : confirmed + đang đến gần → full safety response

# Tuning knobs
TRACK_CONF_GAIN      = 0.30   # +0.30 mỗi frame detect được trong corridor
TRACK_CONF_DECAY     = 0.45   # -0.45 mỗi frame không thấy (decay nhanh hơn gain)
TRACK_CONF_APPROACH  = 0.15   # bonus thêm khi area đang tăng (approaching)
TRACK_CONF_RECEDING  = 0.20   # trừ thêm khi area đang giảm (going away)
TRACK_IOU_MIN        = 0.25   # IoU tối thiểu để ghép track
TRACK_MAX_MISSED     = 5      # frame không thấy → xóa track
TRACK_CONF_CAUTION   = 0.30
TRACK_CONF_REACT     = 0.65
TRACK_AREA_HISTORY   = 6      # số frame để tính area_rate


class ObjectTrack:
    """Một object đang được theo dõi qua các frame."""
    _id_counter = 0

    def __init__(self, det, ovlp: float, frame_idx: int):
        ObjectTrack._id_counter += 1
        self.track_id    = ObjectTrack._id_counter
        self.class_name  = det[1]
        self.conf_det    = det[2]
        self.bbox        = det[3:7]          # (x1,y1,x2,y2)
        self.overlap     = ovlp
        self.confidence  = 0.0              # bắt đầu từ 0, tích lũy dần
        self.missed      = 0
        self.frame_first = frame_idx
        self.frame_last  = frame_idx
        self.area_history = deque(maxlen=TRACK_AREA_HISTORY)
        self.state       = "OBSERVE"        # OBSERVE / CAUTION / REACT

    @property
    def area_ratio(self) -> float:
        if not self.area_history:
            return 0.0
        return self.area_history[-1]

    @property
    def area_rate(self) -> float:
        """d(area)/dt — dương = đang đến gần, âm = đang ra xa."""
        if len(self.area_history) < 2:
            return 0.0
        # Linear fit qua area history
        n = len(self.area_history)
        xs = list(range(n))
        ys = list(self.area_history)
        xm = sum(xs) / n
        ym = sum(ys) / n
        num = sum((x - xm) * (y - ym) for x, y in zip(xs, ys))
        den = sum((x - xm) ** 2 for x in xs)
        return num / den if den > 0 else 0.0

    def update(self, det, ovlp: float, frame_area: float, frame_idx: int):
        """Cập nhật track với detection mới."""
        self.bbox       = det[3:7]
        self.conf_det   = det[2]
        self.overlap    = ovlp
        self.missed     = 0
        self.frame_last = frame_idx

        x1, y1, x2, y2 = det[3:7]
        area = (x2 - x1) * (y2 - y1) / max(frame_area, 1)
        self.area_history.append(area)

        # Confidence update
        gain = TRACK_CONF_GAIN
        rate = self.area_rate
        if rate > 1e-5:          # approaching
            gain += TRACK_CONF_APPROACH
        elif rate < -1e-5:       # receding
            gain -= TRACK_CONF_RECEDING

        self.confidence = min(1.0, self.confidence + gain)
        self._update_state()

    def decay(self):
        """Frame không thấy object."""
        self.missed     += 1
        self.confidence  = max(0.0, self.confidence - TRACK_CONF_DECAY)
        self._update_state()

    def _update_state(self):
        if self.confidence >= TRACK_CONF_REACT:
            self.state = "REACT"
        elif self.confidence >= TRACK_CONF_CAUTION:
            self.state = "CAUTION"
        else:
            self.state = "OBSERVE"

    def is_expired(self) -> bool:
        return self.missed > TRACK_MAX_MISSED


def _iou(b1, b2) -> float:
    """Intersection-over-Union của 2 bbox (x1,y1,x2,y2)."""
    xi1 = max(b1[0], b2[0]); yi1 = max(b1[1], b2[1])
    xi2 = min(b1[2], b2[2]); yi2 = min(b1[3], b2[3])
    inter = max(0, xi2 - xi1) * max(0, yi2 - yi1)
    if inter == 0:
        return 0.0
    a1 = (b1[2] - b1[0]) * (b1[3] - b1[1])
    a2 = (b2[2] - b2[0]) * (b2[3] - b2[1])
    return inter / (a1 + a2 - inter)


class ObservationTracker:
    """
    Quản lý tập hợp ObjectTrack qua các frame.

    Ghép detection → track bằng IoU greedy matching.
    Trả về tracked_detections: list (det, ovlp, track) để
    classify_zone và draw sử dụng.
    """

    def __init__(self):
        self.tracks: list[ObjectTrack] = []

    def update(self, det_overlaps: list, frame_area: float,
               frame_idx: int) -> list:
        """
        det_overlaps: list of (det, ovlp) từ corridor filter.
        Trả về list of (det, ovlp, track) — track có thể là None nếu
        object ở ngoài corridor (ovlp < OVERLAP_IGNORE).
        """
        in_corridor = [(d, ov) for d, ov in det_overlaps
                       if ov >= OVERLAP_IGNORE]
        outside     = [(d, ov) for d, ov in det_overlaps
                       if ov < OVERLAP_IGNORE]

        # ── Greedy IoU matching ───────────────────────────────────────────
        matched_track_ids = set()
        matched_det_ids   = set()
        assignments = {}   # det_idx → track

        for di, (det, ovlp) in enumerate(in_corridor):
            bbox_new = det[3:7]
            best_iou = TRACK_IOU_MIN
            best_t   = None
            for track in self.tracks:
                if track.track_id in matched_track_ids:
                    continue
                if track.class_name != det[1]:
                    continue
                iou = _iou(track.bbox, bbox_new)
                if iou > best_iou:
                    best_iou = iou
                    best_t   = track
            if best_t is not None:
                assignments[di]      = best_t
                matched_track_ids.add(best_t.track_id)
                matched_det_ids.add(di)

        # ── Update matched tracks ─────────────────────────────────────────
        for di, track in assignments.items():
            det, ovlp = in_corridor[di]
            track.update(det, ovlp, frame_area, frame_idx)

        # ── Create new tracks for unmatched detections ────────────────────
        for di, (det, ovlp) in enumerate(in_corridor):
            if di not in matched_det_ids:
                t = ObjectTrack(det, ovlp, frame_idx)
                t.area_history.append(
                    (det[5] - det[3]) * (det[6] - det[4]) / max(frame_area, 1))
                self.tracks.append(t)
                assignments[di] = t

        # ── Decay unmatched tracks ────────────────────────────────────────
        for track in self.tracks:
            if track.track_id not in matched_track_ids:
                track.decay()

        # ── Prune expired tracks ──────────────────────────────────────────
        self.tracks = [t for t in self.tracks if not t.is_expired()]

        # ── Build output list ─────────────────────────────────────────────
        result = []
        for di, (det, ovlp) in enumerate(in_corridor):
            result.append((det, ovlp, assignments.get(di)))
        for det, ovlp in outside:
            result.append((det, ovlp, None))   # outside corridor: no track

        return result


# ─── Safety Decision Logic ────────────────────────────────────────────────────

ZONE_PRIORITY = ["CLEAR", "REACT", "SLOW", "CRAWL", "STOP"]


def downgrade_zone(zone: str) -> str:
    """Reduce zone severity by one level (partial overlap)."""
    idx = ZONE_PRIORITY.index(zone)
    return ZONE_PRIORITY[max(0, idx - 1)]


def classify_zone(tracked_detections: list, frame_area: float,
                  corridor_mask: np.ndarray = None,
                  dist_lut: np.ndarray = None):
    """
    Phân loại nguy hiểm dựa trên 4 tín hiệu ảnh + temporal confidence.

    tracked_detections: list of (det, ovlp, track_or_None)
      - track_or_None: ObjectTrack hoặc None (outside corridor)

    Logic xử lý:
      ovlp < OVERLAP_IGNORE  → outside path, bỏ qua
      track.state == OBSERVE → thấy lần đầu, chưa chắc → không kích hoạt
      track.state == CAUTION → đã confirm vài frame → downgrade zone 1 level
      track.state == REACT   → confirmed + đang đến gần → full response

    Zone từ bbox area ratio (không cần khoảng cách tuyệt đối):
      area >= AREA_STOP  → STOP
      area >= AREA_CRAWL → CRAWL  (obj to: gần)
      area >= AREA_SLOW  → SLOW   (obj vừa)
      area >= AREA_REACT → REACT  (obj nhỏ: xa)
      else               → CLEAR

    area_rate > 0 (approaching): +1 zone severity nếu CAUTION/REACT
    area_rate < 0 (receding):    -1 zone severity (giống người nhả ga lại)

    Returns (zone, speed_limit, worst_det, confidence_display, det_items)
    det_items: list of (det, ovlp, track_or_None) để draw
    """
    worst_zone = "CLEAR"
    worst_det  = None
    worst_conf_display = 0.0   # confidence của worst track để hiển thị HUD

    for item in tracked_detections:
        det, ovlp, track = item
        _, class_name, conf, x1, y1, x2, y2 = det

        # ── Outside corridor → bỏ qua (đã lọc trong ObservationTracker) ────
        if ovlp < OVERLAP_IGNORE:
            continue

        # ── Chưa confirm (OBSERVE) → không kích hoạt ──────────────────────
        if track is None or track.state == "OBSERVE":
            continue

        # ── Tính zone từ bbox area (không cần meter) ───────────────────────
        bbox_area  = (x2 - x1) * (y2 - y1)
        area_ratio = bbox_area / frame_area if frame_area > 0 else 0

        if area_ratio >= AREA_STOP:
            zone = "STOP"
        elif area_ratio >= AREA_CRAWL:
            zone = "CRAWL"
        elif area_ratio >= AREA_SLOW:
            zone = "SLOW"
        elif area_ratio >= AREA_REACT:
            zone = "REACT"
        else:
            zone = "CLEAR"

        # ── Điều chỉnh theo area_rate (approaching / receding) ────────────
        rate = track.area_rate if track else 0.0
        if rate > 5e-5 and zone != "STOP":
            # Đang đến gần → tăng 1 level nếu đang CAUTION trở lên
            if track.state == "REACT":
                z_idx = ZONE_PRIORITY.index(zone)
                zone  = ZONE_PRIORITY[min(z_idx + 1, len(ZONE_PRIORITY) - 1)]
        elif rate < -5e-5:
            # Đang ra xa → hạ 1 level
            zone = downgrade_zone(zone)

        # ── CAUTION: hạ thêm 1 level (quan sát, chưa full response) ───────
        if track.state == "CAUTION":
            zone = downgrade_zone(zone)

        # ── Overlap weighting ──────────────────────────────────────────────
        if ovlp < OVERLAP_PARTIAL:
            zone = downgrade_zone(zone)

        # ── Update worst ───────────────────────────────────────────────────
        if ZONE_PRIORITY.index(zone) > ZONE_PRIORITY.index(worst_zone):
            worst_zone         = zone
            worst_det          = det
            worst_conf_display = track.confidence if track else 0.0
        elif ZONE_PRIORITY.index(zone) == ZONE_PRIORITY.index(worst_zone):
            c = track.confidence if track else 0.0
            if c > worst_conf_display:
                worst_conf_display = c
                worst_det          = det

    return worst_zone, SPEED_MAP[worst_zone], worst_det, worst_conf_display, tracked_detections


# ─── Overlay-Based Corridor (replaces geometric CorridorProjector) ───────────

def _make_geometric_corridor_mask(target_w: int, target_h: int) -> tuple:
    """
    Tạo corridor mask hình thang từ camera intrinsics.
    Dùng cho back/left/right camera (không có bulldog_overlay PNG riêng).

    Calibrated từ gray-line markers của bulldog_overlay.png:
      row 31.4% → 4m (SLOW threshold)
      row 79.3% → 2m (CRAWL threshold)
    Tương ứng with FOV và corridor width thật.
    """
    lut = build_distance_lut(target_h, target_w)
    f_px = (target_w / 2) / math.tan(math.radians(CAM_REAL_FOV_H_DEG / 2))
    cx   = target_w // 2

    pts_l, pts_r = [], []
    for y in range(target_h):
        d = float(lut[y])
        if math.isinf(d) or d > CAM_FAR_DIST:
            continue
        half_px = int(f_px * CORRIDOR_HALF / max(d, 0.01))
        pts_l.append((cx - half_px, y))
        pts_r.append((cx + half_px, y))

    mask = np.zeros((target_h, target_w), np.uint8)
    if len(pts_l) >= 3:
        poly = np.array(pts_l + pts_r[::-1], dtype=np.int32)
        cv2.fillPoly(mask, [poly], 255)
        return poly, mask
    # extreme fallback
    x0, x1 = int(target_w * 0.35), int(target_w * 0.65)
    mask[:, x0:x1] = 255
    poly = np.array([(x0, 0), (x1, 0), (x1, target_h - 1), (x0, target_h - 1)], np.int32)
    return poly, mask


def load_overlay_corridor(overlay_path: str, target_w: int, target_h: int,
                           cam_name: str = "front"):
    """
    Extract corridor mask + polygon.

    Front camera  → dùng bulldog_overlay.png:
      - Scale với aspect ratio đúng (4:3), đặt centered horizontally
      - Trả về overlay_bgra để blend lên video
      - Corridor mask extract từ green pixels của PNG

    Back / left / right → dùng geometric corridor (camera intrinsics):
      - overlay_bgra = None (không blend PNG — PNG chỉ thiết kế cho front)
      - Corridor mask tính từ distance LUT + FOV

    Returns:
        corridor_poly  np.int32 shape (N,2)
        corridor_mask  np.uint8 shape (H,W)
        overlay_bgra   np.uint8 shape (H,W,4) hoặc None (non-front cameras)
    """
    # ── Non-front cameras: geometric mask only, no PNG blend ─────────────────
    if cam_name != "front":
        poly, mask = _make_geometric_corridor_mask(target_w, target_h)
        print(f"[Corridor] [{cam_name}]: geometric mask {target_w}×{target_h}, "
              f"coverage={mask.mean()*100/255:.1f}%")
        return poly, mask, None   # overlay_bgra = None

    # ── Front camera: load bulldog_overlay.png ────────────────────────────────
    img = cv2.imread(overlay_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        print(f"[Overlay] Not found: {overlay_path} — fallback geometric")
        poly, mask = _make_geometric_corridor_mask(target_w, target_h)
        return poly, mask, None

    # Ensure BGRA source
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)

    src_h, src_w = img.shape[:2]

    # Scale maintaining aspect ratio (4:3 → centered on 16:9 frame)
    # Match approach of gdkpixbufoverlay: keep AR, fill height, center H.
    scale   = min(target_w / src_w, target_h / src_h)
    sw      = int(src_w * scale)
    sh      = int(src_h * scale)
    resized = cv2.resize(img, (sw, sh), interpolation=cv2.INTER_LINEAR)

    # Embed into full-frame canvas (black/transparent background)
    canvas  = np.zeros((target_h, target_w, 4), np.uint8)
    ox      = (target_w - sw) // 2   # center horizontally
    oy      = (target_h - sh) // 2   # center vertically (should be ~0 when filling height)
    canvas[oy:oy + sh, ox:ox + sw] = resized
    overlay_bgra = canvas

    # Extract corridor mask from green pixels (in canvas space)
    bgr     = canvas[:, :, :3].copy()
    visible = (canvas[:, :, 3] > 30).astype(np.uint8)
    hsv     = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    green   = cv2.inRange(hsv,
                          np.array([35, 80, 80], np.uint8),
                          np.array([85, 255, 255], np.uint8)) & visible

    mid = target_w // 2
    outer_l, outer_r = [], []
    for y in range(target_h):
        idx = np.where(green[y] > 0)[0]
        li  = idx[idx < mid]
        ri  = idx[idx >= mid]
        if len(li) and len(ri):
            outer_l.append((int(li[0]),  y))
            outer_r.append((int(ri[-1]), y))

    corridor_mask = np.zeros((target_h, target_w), np.uint8)
    if len(outer_l) >= 3 and len(outer_r) >= 3:
        corridor_poly = np.array(outer_l + outer_r[::-1], dtype=np.int32)
        cv2.fillPoly(corridor_mask, [corridor_poly], 255)
    else:
        corridor_poly, corridor_mask = _make_geometric_corridor_mask(target_w, target_h)
        print(f"[Overlay] Green not detected in PNG — using geometric fallback")

    print(f"[Overlay] [{cam_name}] PNG loaded: scaled {sw}×{sh} → canvas {target_w}×{target_h}, "
          f"corridor {corridor_mask.mean()*100/255:.1f}%")
    return corridor_poly, corridor_mask, overlay_bgra


def build_distance_lut(H: int, W: int,
                        pitch_deg: float = CAM_REAL_PITCH_DEG,
                        fov_h_deg: float = CAM_REAL_FOV_H_DEG,
                        cam_h: float = CAM_REAL_HEIGHT_M) -> np.ndarray:
    """
    Ground-plane pinhole model: pixel row → real-world forward distance (m).

    Uses camera height + pitch + horizontal FOV (from camera_safety_v2.py params).
    Calibrated against bulldog_overlay.png gray distance markers:
      row 31.4% ≈ 4.0m,  row 79.3% ≈ 2.0m

    Returns array shape (H,) float32; np.inf = sky / above horizon.
    """
    fov_h  = math.radians(fov_h_deg)
    fov_v  = 2 * math.atan(math.tan(fov_h / 2) * H / W)
    cy     = H / 2.0
    fy     = cy / math.tan(fov_v / 2)
    pitch  = math.radians(pitch_deg)
    lut    = np.full(H, np.inf, dtype=np.float32)
    for y in range(H):
        alpha = math.atan((y - cy) / fy)
        total = -pitch + alpha          # pitch is negative (tilt down) → -pitch > 0
        if total > 0.01:
            lut[y] = cam_h / math.tan(total)
    return lut


def distance_from_lut(y_bottom: int, lut: np.ndarray,
                       class_name: str = "") -> float:
    """
    Real ground-plane distance from bbox bottom-y.
    Subtracts class-specific safety margin (person → most conservative).
    Matches CLASS_MARGIN_M from camera_safety_v2.py.
    """
    y   = int(np.clip(y_bottom, 0, len(lut) - 1))
    raw = float(lut[y])
    if math.isinf(raw):
        raw = CAM_FAR_DIST      # above horizon → treat as far

    CLASS_MARGIN = {"person": 1.5, "bicycle": 1.2, "motorcycle": 1.0,
                    "car": 0.8,  "bus": 0.8,  "truck": 0.8}
    margin = CLASS_MARGIN.get(class_name, 0.8)
    return max(0.2, raw - margin)


def corridor_overlap_mask(bbox_xyxy, corridor_mask: np.ndarray) -> float:
    """
    Fraction of bbox bottom-60% that overlaps with the corridor mask.
    Faster and more accurate than polygon intersection.
    Returns 0.0–1.0.
    """
    x1, y1, x2, y2 = [int(v) for v in bbox_xyxy]
    H, W = corridor_mask.shape[:2]
    x1 = max(0, min(x1, W - 1))
    x2 = max(0, min(x2, W - 1))
    y1 = max(0, min(y1, H - 1))
    y2 = max(0, min(y2, H - 1))
    if x2 <= x1 or y2 <= y1:
        return 0.0
    y_top = int(y1 + (y2 - y1) * 0.4)   # bottom 60% = ground contact zone
    roi   = corridor_mask[y_top:y2, x1:x2]
    if roi.size == 0:
        return 0.0
    return float(roi.mean()) / 255.0


def apply_arc_shift_to_mask(mask: np.ndarray, dist_lut: np.ndarray,
                              lin_v: float, ang_z: float) -> np.ndarray:
    """
    Per-row horizontal shift of corridor mask for turning motion.

    At row y, ground distance d = lut[y], focal length f_px:
      shift_px = f_px * d / (2 * R)   where R = lin_v / ang_z

    This correctly shifts the corridor center by the arc curvature amount,
    without distorting the corridor width.
    """
    if abs(ang_z) < 0.05 or abs(lin_v) < 0.05:
        return mask
    R = lin_v / ang_z
    if abs(R) < 0.5:        # impractically tight turn
        return mask

    H, W  = mask.shape
    f_px  = (W / 2) / math.tan(math.radians(CAM_REAL_FOV_H_DEG / 2))
    shifted = np.zeros_like(mask)
    for y in range(H):
        d = float(dist_lut[y])
        if math.isinf(d) or d > 20:
            continue
        sp = int(np.clip(f_px * d / (2 * R), -W // 3, W // 3))
        if sp == 0:
            shifted[y] = mask[y]
        elif sp > 0:
            shifted[y, sp:] = mask[y, :W - sp]
        else:
            shifted[y, :W + sp] = mask[y, -sp:]
    return shifted


def load_cmdvel_csv(session_dir: Path) -> list:
    """
    Load cmd_vel from bag CSV if available.
    Returns list of {'t_s': float, 'v': float, 'omega': float}.
    Tries: session_dir/cmd_vel.csv, topics/cmd_vel*.csv
    """
    candidates = [
        session_dir / "cmd_vel.csv",
        session_dir / "topics" / "cmd_vel.csv",
    ]
    for p in candidates:
        if p.exists():
            rows = []
            try:
                with open(p) as f:
                    reader = csv.DictReader(f)
                    for row in reader:
                        rows.append({
                            't_s':  float(row.get('t', row.get('timestamp', 0))),
                            'v':    float(row.get('linear.x', row.get('linear_x', 0))),
                            'omega': float(row.get('angular.z', row.get('angular_z', 0))),
                        })
                print(f"[CmdVel] Loaded {len(rows)} rows from {p}")
                return rows
            except Exception as e:
                print(f"[CmdVel] Failed to read {p}: {e}")
    return []  # empty → use defaults


def cmdvel_at_time(cmdvel_rows: list, t_s: float) -> tuple:
    """Lookup cmd_vel at timestamp t_s. Returns (v, omega)."""
    if not cmdvel_rows:
        return 0.0, 0.0
    # Binary search for nearest timestamp
    lo, hi = 0, len(cmdvel_rows) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cmdvel_rows[mid]['t_s'] < t_s:
            lo = mid + 1
        else:
            hi = mid
    row = cmdvel_rows[lo]
    return row['v'], row['omega']


class SpeedSmoother:
    """Asymmetric rate limiter: drop fast on danger, recover slowly on clear."""

    def __init__(self, fast_drop=FAST_DROP, slow_rise=SLOW_RISE, initial=MAX_SPEED):
        self.speed = initial
        self.fast_drop = fast_drop
        self.slow_rise = slow_rise
        self._last_t = time.time()

    def update(self, target: float) -> float:
        now = time.time()
        dt = min(now - self._last_t, 0.5)
        self._last_t = now

        if target < self.speed:
            # Danger: drop fast
            self.speed = max(target, self.speed - self.fast_drop * dt)
        else:
            # Clear: rise slow
            self.speed = min(target, self.speed + self.slow_rise * dt)
        return self.speed

# ─── Visualization ────────────────────────────────────────────────────────────

def draw_safety_overlay(frame: np.ndarray, zone: str, smoothed_speed: float,
                         det_overlaps: list, frame_area: float,
                         track_conf_worst: float, cam_name: str,
                         fps_actual: float,
                         overlay_bgra: np.ndarray = None,
                         corridor_mask: np.ndarray = None) -> np.ndarray:
    """Vẽ semantic safety HUD + corridor overlay lên frame."""
    h, w = frame.shape[:2]

    # ── 1. Blend bulldog_overlay.png (exact calibrated corridor) ───────────
    if overlay_bgra is not None:
        bgr_ov = overlay_bgra[:, :, :3].astype(np.float32)
        a_ov   = overlay_bgra[:, :, 3].astype(np.float32) / 255.0 * 0.50
        a_ov   = a_ov[:, :, np.newaxis]
        frame  = (bgr_ov * a_ov + frame.astype(np.float32) * (1 - a_ov)).astype(np.uint8)

    overlay = frame.copy()

    # ── 2. Zone color strip (top) ────────────────────────────────────────────
    color = ZONE_COLOR[zone]
    cv2.rectangle(overlay, (0, 0), (w, 7), color, -1)

    # ── 3. HUD panel ────────────────────────────────────────────────────────
    cv2.rectangle(overlay, (0, 8), (360, 130), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.55, frame, 0.45, 0, overlay)

    cv2.putText(overlay, f"{zone}", (10, 38),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)
    cv2.putText(overlay, f"{smoothed_speed:.1f} m/s", (10, 68),
                cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)

    # Track confidence bar (nhỏ, cạnh speed)
    conf_pct = int(track_conf_worst * 100)
    conf_color = (0, 255, 0) if track_conf_worst < TRACK_CONF_CAUTION else \
                 (0, 165, 255) if track_conf_worst < TRACK_CONF_REACT else \
                 (0, 0, 255)
    cv2.putText(overlay, f"conf={conf_pct}%  {fps_actual:.0f}fps", (10, 90),
                cv2.FONT_HERSHEY_SIMPLEX, 0.50, conf_color, 1)

    n_active = sum(1 for _, ov, _ in det_overlaps if ov >= OVERLAP_IGNORE)
    n_react  = sum(1 for _, ov, t in det_overlaps if t and t.state == "REACT")
    n_total  = len(det_overlaps)
    cv2.putText(overlay,
                f"det {n_active}/{n_total} corridor | {n_react} REACT",
                (10, 112), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 220, 120), 1)
    cv2.putText(overlay, cam_name.upper(), (w - 165, 32),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)

    # ── 4. Speed bar (right edge) ────────────────────────────────────────────
    bar_h  = int(h * 0.6)
    bar_x  = w - 20
    bar_y0 = h // 5
    cv2.rectangle(overlay, (bar_x - 10, bar_y0), (bar_x + 5, bar_y0 + bar_h),
                  (40, 40, 40), -1)
    fill = int(bar_h * smoothed_speed / MAX_SPEED)
    cv2.rectangle(overlay, (bar_x - 10, bar_y0 + bar_h - fill),
                  (bar_x + 5, bar_y0 + bar_h), color, -1)

    # ── 5. Detection boxes — style theo track state ────────────────────────
    # OBSERVE  : dashed gray box  → chưa confirm
    # CAUTION  : solid thin orange → đang theo dõi
    # REACT    : solid thick red   → full response
    # outside  : dark gray thin
    _STATE_COLOR = {"OBSERVE": (160, 160, 0), "CAUTION": (0, 165, 255),
                    "REACT": (0, 0, 255)}

    for item in det_overlaps:
        det, ovlp, track = item
        _, class_name, conf, x1, y1, x2, y2 = det
        base_color = CLASS_COLOR.get(class_name, (255, 255, 255))

        if ovlp < OVERLAP_IGNORE:
            det_color = (80, 80, 80)
            thickness = 1
            state_tag = "OOC"
        elif track is None or track.state == "OBSERVE":
            det_color = _STATE_COLOR["OBSERVE"]
            thickness = 1
            state_tag = f"obs {int((track.confidence if track else 0)*100)}%"
        elif track.state == "CAUTION":
            det_color = _STATE_COLOR["CAUTION"]
            thickness = 2
            state_tag = f"cau {int(track.confidence*100)}%"
        else:  # REACT
            det_color = _STATE_COLOR["REACT"]
            thickness = 3
            state_tag = f"REACT {int(track.confidence*100)}%"

        cv2.rectangle(overlay, (x1, y1), (x2, y2), det_color, thickness)

        # Confidence bar bên trong bbox (bottom edge)
        if track is not None:
            bar_w = int((x2 - x1) * track.confidence)
            cv2.rectangle(overlay, (x1, y2 - 4), (x1 + bar_w, y2),
                          det_color, -1)

        area_r = (x2 - x1) * (y2 - y1) / max(frame_area, 1)
        label = f"{class_name} {conf:.0%} {area_r*100:.1f}% {state_tag}"
        lx, ly = max(x1, 2), max(y1 - 6, 16)
        cv2.rectangle(overlay, (lx - 2, ly - 14),
                      (lx + len(label) * 8, ly + 2), (0, 0, 0), -1)
        cv2.putText(overlay, label, (lx, ly),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, det_color, 1)

    return overlay


# ─── Per-camera processor ─────────────────────────────────────────────────────

def process_camera(video_path: str, output_path: str, detector,
                   skip: int = 1, max_frames: int = 0,
                   cmdvel_rows: list = None,
                   overlay_path: str = None) -> list:
    """
    Process một video, trả về list rows CSV.

    overlay_path : đường dẫn tới bulldog_overlay.png.
                   None → no corridor filter (legacy mode).
    cmdvel_rows  : list từ load_cmdvel_csv(), dùng cho curved corridor.
    """
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open {video_path}")
        return []

    fps_in = cap.get(cv2.CAP_PROP_FPS) or 30.0
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    frame_area = w * h

    fps_out = fps_in / max(skip, 1)
    out = cv2.VideoWriter(output_path,
                          cv2.VideoWriter_fourcc(*'mp4v'),
                          fps_out, (w, h))

    cam_name    = Path(video_path).stem.replace("camera_", "")
    smoother    = SpeedSmoother()
    tracker     = ObservationTracker()   # temporal confidence tracker
    cmdvel_rows = cmdvel_rows or []

    # ── Load overlay corridor + distance LUT (once per camera) ─────────────
    corridor_mask_base = None
    overlay_bgra_base  = None
    corridor_poly      = None

    if overlay_path:
        corridor_poly, corridor_mask_base, overlay_bgra_base = \
            load_overlay_corridor(overlay_path, w, h, cam_name)

    dist_lut = build_distance_lut(h, w)  # always build LUT

    rows       = []
    frame_idx  = 0
    fps_window = deque(maxlen=20)

    print(f"  [{cam_name}] {w}×{h} @ {fps_in:.0f}fps, {total} frames → {output_path}")

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        frame_idx += 1
        if (frame_idx - 1) % max(skip, 1) != 0:
            continue
        if max_frames and frame_idx > max_frames:
            break

        t_s = (frame_idx - 1) / fps_in

        # cmd_vel for this frame (corridor curvature)
        lin_v, ang_z = cmdvel_at_time(cmdvel_rows, t_s)

        # Apply arc shift to corridor mask if turning
        if corridor_mask_base is not None:
            corridor_mask = apply_arc_shift_to_mask(
                corridor_mask_base, dist_lut, lin_v, ang_z)
        else:
            corridor_mask = corridor_mask_base  # None

        t0 = time.time()
        detections = detector.detect(frame)

        # ── Corridor overlap cho từng detection ──────────────────────────────
        det_with_ovlp = []
        for det in detections:
            _, class_name, conf, x1, y1, x2, y2 = det
            if corridor_mask is not None:
                ovlp = corridor_overlap_mask((x1, y1, x2, y2), corridor_mask)
            else:
                ovlp = 1.0
            det_with_ovlp.append((det, ovlp))

        # ── Temporal tracker update ───────────────────────────────────────────
        tracked = tracker.update(det_with_ovlp, frame_area, frame_idx)

        # ── Classify zone (dùng track state, không dùng dist LUT) ────────────
        zone, speed_target, worst_det, worst_conf_disp, _ = classify_zone(
            tracked, frame_area,
        )
        smoothed = smoother.update(speed_target)

        t_now = time.time()
        fps_window.append(1.0 / max(t_now - t0, 0.001))
        fps_actual = float(np.mean(fps_window))

        # Draw with overlay PNG blending
        out_frame = draw_safety_overlay(
            frame, zone, smoothed, tracked,
            frame_area, worst_conf_disp, cam_name, fps_actual,
            overlay_bgra  = overlay_bgra_base,
            corridor_mask = corridor_mask,
        )
        out.write(out_frame)

        # Log
        n_det      = len(detections)
        n_corridor = sum(1 for _, ov, t in tracked if ov >= OVERLAP_IGNORE)
        n_react    = sum(1 for _, ov, t in tracked if t and t.state == "REACT")
        worst_class = worst_det[1] if worst_det else ""
        worst_conf  = worst_det[2] if worst_det else 0.0
        rows.append({
            "frame":          frame_idx,
            "t_s":            round(t_s, 3),
            "cam":            cam_name,
            "zone":           zone,
            "speed_target":   round(speed_target, 2),
            "speed_smoothed": round(smoothed, 2),
            "track_conf":     round(worst_conf_disp, 2),
            "n_detections":   n_det,
            "n_in_corridor":  n_corridor,
            "n_react":        n_react,
            "worst_class":    worst_class,
            "worst_conf":     round(worst_conf, 2),
            "cmd_v":          round(lin_v, 2),
            "cmd_omega":      round(ang_z, 3),
            "inference_ms":   round((t_now - t0) * 1000, 1),
        })

        if frame_idx % 60 == 0:
            pct = frame_idx / total * 100 if total else 0
            print(f"    [{cam_name}] {frame_idx}/{total} ({pct:.0f}%) "
                  f"| zone={zone} speed={smoothed:.1f}m/s conf={worst_conf_disp:.2f} "
                  f"| det {n_corridor}/{n_det} corridor | {n_react} REACT "
                  f"| {fps_actual:.1f} fps")

    cap.release()
    out.release()
    return rows


# ─── Summary ──────────────────────────────────────────────────────────────────

def print_summary(all_rows: list, session_name: str):
    if not all_rows:
        print("No data.")
        return

    from collections import Counter

    print("\n" + "="*60)
    print(f" Semantic Safety Summary — {session_name}")
    print("="*60)

    # Per camera
    cams = sorted(set(r["cam"] for r in all_rows))
    for cam in cams:
        rows = [r for r in all_rows if r["cam"] == cam]
        zone_counts = Counter(r["zone"] for r in rows)
        n = len(rows)
        avg_speed = np.mean([r["speed_smoothed"] for r in rows])
        avg_inf   = np.mean([r["inference_ms"] for r in rows])

        print(f"\n  Camera: {cam.upper()} ({n} frames)")
        print(f"    Avg speed limit : {avg_speed:.2f} m/s  (max {MAX_SPEED} m/s)")
        print(f"    Avg inference   : {avg_inf:.1f} ms/frame")
        print(f"    Zone breakdown  :", end="")
        for zone in ["CLEAR","REACT","SLOW","CRAWL","STOP"]:
            pct = zone_counts.get(zone, 0) / n * 100
            if pct > 0:
                print(f" {zone}={pct:.0f}%", end="")
        print()

        det_rows = [r for r in rows if r["n_detections"] > 0]
        if det_rows:
            class_counts = Counter(r["worst_class"] for r in det_rows if r["worst_class"])
            print(f"    Top detections  : {dict(class_counts.most_common(3))}")

    # Overall
    total_frames = len(all_rows)
    stop_pct = sum(1 for r in all_rows if r["zone"] == "STOP") / total_frames * 100
    slow_pct = sum(1 for r in all_rows if r["zone"] in ("SLOW","CRAWL","STOP")) / total_frames * 100
    print(f"\n  OVERALL: {total_frames} frames")
    print(f"    Frames requiring slow/stop : {slow_pct:.1f}%")
    print(f"    Frames requiring STOP      : {stop_pct:.1f}%")
    print("="*60)


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="Semantic Safety Offline Demo")
    parser.add_argument("--session", type=str, default="",
                        help="Path to session folder (contains camera_*.mp4)")
    parser.add_argument("--video", type=str, default="",
                        help="Single video file path")
    parser.add_argument("--name", type=str, default="camera",
                        help="Camera name (used with --video)")
    parser.add_argument("--model", type=str,
                        default=os.path.expanduser("~/.cache/autopilot/yolov8n.onnx"),
                        help="Path to yolov8n.onnx")
    parser.add_argument("--no-model", action="store_true",
                        help="Skip ONNX, use HOG fallback (person only)")
    parser.add_argument("--conf", type=float, default=0.35,
                        help="Detection confidence threshold")
    parser.add_argument("--skip", type=int, default=1,
                        help="Process every N-th frame (1=all, 2=half, 3=1/3...)")
    parser.add_argument("--cameras", type=str, default="front,back,left,right",
                        help="Comma-separated camera names to process")
    parser.add_argument("--max-frames", type=int, default=0,
                        help="Max frames per camera (0=all)")
    # Corridor overlay
    parser.add_argument("--overlay", type=str, default=BULLDOG_OVERLAY_DEFAULT,
                        help="Path to bulldog_overlay.png (default: auto-detect from repo root)")
    parser.add_argument("--no-corridor", action="store_true",
                        help="Disable corridor filter (legacy mode — react to all detections)")
    args = parser.parse_args()

    overlay_path = None if args.no_corridor else args.overlay
    if overlay_path and not os.path.exists(overlay_path):
        print(f"[WARN] Overlay not found: {overlay_path}")
        print(f"[WARN] Run without corridor filter. Use --overlay /path/to/bulldog_overlay.png")
        overlay_path = None

    # Determine input files
    if args.session:
        session_dir = Path(args.session).expanduser()
        cam_names = [c.strip() for c in args.cameras.split(",")]
        videos = []
        for cam in cam_names:
            p = session_dir / f"camera_{cam}.mp4"
            if p.exists():
                videos.append((str(p), cam))
            else:
                print(f"[SKIP] {p} not found")
        session_name = session_dir.name
        out_dir = session_dir / "output"
    elif args.video:
        videos = [(args.video, args.name)]
        session_name = Path(args.video).stem
        out_dir = Path(args.video).parent / "output"
    else:
        parser.print_help()
        sys.exit(1)

    out_dir.mkdir(parents=True, exist_ok=True)

    if not videos:
        print("[ERROR] No video files found.")
        sys.exit(1)

    # Build detector
    if args.no_model:
        detector = HOGDetector()
    else:
        os.makedirs(os.path.dirname(args.model), exist_ok=True)
        detector = YOLOv8Detector(args.model, conf_thr=args.conf)
        if not detector.available:
            print("[INFO] ONNX not found — falling back to HOG")
            print(f"[INFO] To download: wget -O {args.model} {YOLOv8Detector.MODEL_URL}")
            detector = HOGDetector()

    print(f"\n{'='*60}")
    print(f" Semantic Safety Offline — {session_name}")
    print(f" Cameras    : {[v[1] for v in videos]}")
    print(f" Detector   : {'YOLOv8n' if isinstance(detector, YOLOv8Detector) else 'HOG fallback'}")
    print(f" Skip       : every {args.skip} frame(s)")
    print(f" Output dir : {out_dir}")
    print(f"{'='*60}\n")

    # Load cmd_vel if available
    cmdvel_rows = []
    if args.session:
        cmdvel_rows = load_cmdvel_csv(session_dir)
        if not cmdvel_rows:
            print("[CmdVel] No CSV found — using straight corridor (v=0, ω=0)")

    if overlay_path:
        print(f"[Corridor] Using overlay: {overlay_path}")
        print(f"[Corridor] Distance LUT: h={CAM_REAL_HEIGHT_M}m pitch={CAM_REAL_PITCH_DEG}° fov={CAM_REAL_FOV_H_DEG}°")
    else:
        print("[Corridor] No overlay — distance from area ratio (fallback)")

    # Process each camera
    all_rows = []
    t_total = time.time()

    for video_path, cam_name in videos:
        out_path = str(out_dir / f"{cam_name}_safety.mp4")
        rows = process_camera(video_path, out_path, detector,
                              skip=args.skip, max_frames=args.max_frames,
                              cmdvel_rows=cmdvel_rows,
                              overlay_path=overlay_path)
        all_rows.extend(rows)

    # Save CSV
    if all_rows:
        csv_path = out_dir / "semantic_safety_log.csv"
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=all_rows[0].keys())
            writer.writeheader()
            writer.writerows(all_rows)
        print(f"\n[CSV] Saved {len(all_rows)} rows → {csv_path}")

    print_summary(all_rows, session_name)
    print(f"\n[DONE] Total time: {time.time()-t_total:.1f}s")
    print(f"Output videos: {out_dir}/")


if __name__ == "__main__":
    main()
