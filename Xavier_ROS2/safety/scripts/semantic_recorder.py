#!/usr/bin/env python3
"""
semantic_recorder.py — Record RTSP + overlay semantic safety data

Ghi video từ camera với overlay:
  - Semantic speed limit (màu theo mức độ nguy hiểm)
  - Status label (CLEAR / REACT / SLOW / CRAWL / STOP)
  - Actual odom speed
  - Drive mode
  - HOG bounding boxes (detector chạy local, không cần topic)
  - Timestamp

Output: /tmp/semantic_rec_YYYYMMDD_HHMMSS.mp4

Usage:
  python3 semantic_recorder.py [--duration 120] [--camera rtsp://...] [--out /tmp/out.mp4]

KHÔNG thay đổi bất kỳ thứ gì trên robot. Chỉ observe + ghi video.
"""

import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from cargobot_msgs.msg import DriveState

DRIVE_MODE_NAMES = {0: "IDLE", 1: "AP", 2: "RC", 3: "JOY"}

# Color palette (BGR)
COLOR_CLEAR  = (50, 200, 50)    # green
COLOR_REACT  = (50, 200, 255)   # yellow-ish
COLOR_SLOW   = (0, 140, 255)    # orange
COLOR_CRAWL  = (0, 50, 255)     # red-orange
COLOR_STOP   = (0, 0, 230)      # red
COLOR_BG     = (20, 20, 20)

def label_color(label: str):
    l = label.upper()
    if 'STOP'  in l: return COLOR_STOP
    if 'CRAWL' in l: return COLOR_CRAWL
    if 'SLOW'  in l: return COLOR_SLOW
    if 'REACT' in l: return COLOR_REACT
    return COLOR_CLEAR


class RecorderNode(Node):
    def __init__(self):
        super().__init__('semantic_recorder')
        self._lock = threading.Lock()
        self._odom_v        = 0.0
        self._drive_mode    = -1
        self._actual_v      = 0.0
        self._sem_limit     = 3.5
        self._sem_label     = 'N/A'
        self._sem_age       = 999.0
        self._sem_stamp     = 0.0

        self.create_subscription(Twist,      '/cmd_vel',               self._cb_cmd,   10)
        self.create_subscription(Odometry,   '/odom',                  self._cb_odom,  10)
        self.create_subscription(DriveState, '/drive_state',           self._cb_drive, 10)
        self.create_subscription(Float32,    '/semantic_speed_limit',  self._cb_sem,   10)
        self.create_subscription(String,     '/semantic_safety_status',self._cb_stat,  10)

    def _cb_cmd(self, m):
        with self._lock: self._actual_v = m.linear.x
    def _cb_odom(self, m):
        with self._lock: self._odom_v = m.twist.twist.linear.x
    def _cb_drive(self, m):
        with self._lock: self._drive_mode = m.drive_mode_state
    def _cb_sem(self, m):
        with self._lock:
            self._sem_limit = float(m.data)
            self._sem_stamp = time.time()
    def _cb_stat(self, m):
        with self._lock:
            self._sem_label = m.data

    def snapshot(self):
        with self._lock:
            age = round(time.time() - self._sem_stamp, 1) if self._sem_stamp > 0 else 999.0
            return dict(
                odom_v    = self._odom_v,
                actual_v  = self._actual_v,
                drive_mode= DRIVE_MODE_NAMES.get(self._drive_mode, '?'),
                sem_limit = self._sem_limit,
                sem_label = self._sem_label,
                sem_age   = age,
            )


def draw_overlay(frame: np.ndarray, state: dict, t_elapsed: float,
                 hog, hog_scale=1.05) -> np.ndarray:
    h, w = frame.shape[:2]

    # ── HOG detection ──────────────────────────────────────────────────────
    small = cv2.resize(frame, (w // 2, h // 2))
    gray  = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    rects, weights = hog.detectMultiScale(
        gray, winStride=(8, 8), padding=(4, 4), scale=hog_scale)
    for i, (x, y, bw, bh) in enumerate(rects):
        x2, y2 = x*2, y*2
        bw2, bh2 = bw*2, bh*2
        conf = float(weights[i]) if len(weights) > i else 0.0
        color = (0, 120, 255) if conf > 0.5 else (0, 200, 200)
        cv2.rectangle(frame, (x2, y2), (x2+bw2, y2+bh2), color, 2)
        cv2.putText(frame, f'{conf:.2f}', (x2, y2-6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    # ── HUD overlay ────────────────────────────────────────────────────────
    label     = state['sem_label'].split(':')[0]
    sem_limit = state['sem_limit']
    odom_v    = state['odom_v']
    actual_v  = state['actual_v']
    drive_m   = state['drive_mode']
    sem_age   = state['sem_age']

    col = label_color(label)

    # Top bar background
    cv2.rectangle(frame, (0, 0), (w, 90), (10, 10, 10), -1)
    cv2.rectangle(frame, (0, 0), (w, 90), col, 2)

    # Big status label
    cv2.putText(frame, label, (16, 58),
                cv2.FONT_HERSHEY_DUPLEX, 1.8, col, 3)

    # Speed limit bar
    bar_x, bar_y, bar_w, bar_h = w - 260, 12, 240, 30
    max_speed = 3.5
    fill = int(bar_w * min(sem_limit, max_speed) / max_speed)
    cv2.rectangle(frame, (bar_x, bar_y), (bar_x+bar_w, bar_y+bar_h), (60,60,60), -1)
    cv2.rectangle(frame, (bar_x, bar_y), (bar_x+fill, bar_y+bar_h), col, -1)
    cv2.putText(frame, f'SEM LIMIT  {sem_limit:.2f} m/s',
                (bar_x, bar_y + bar_h + 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1)

    # Bottom-left info strip
    cv2.rectangle(frame, (0, h-50), (w, h), (10,10,10), -1)
    info = (f't={t_elapsed:.0f}s  |  mode={drive_m}  |  '
            f'odom={odom_v:+.2f}  actual_v={actual_v:.2f}  |  '
            f'sem_age={sem_age:.1f}s')
    cv2.putText(frame, info, (10, h-16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 200), 1)

    # Timestamp
    ts = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    cv2.putText(frame, ts, (w - 230, h - 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)

    # Would-cap warning
    if sem_limit < actual_v - 0.05 and actual_v > 0.1:
        msg = f'*** WOULD CAP  -{actual_v - sem_limit:.2f} m/s ***'
        cv2.rectangle(frame, (0, 95), (w, 135), (0,0,180), -1)
        cv2.putText(frame, msg, (16, 125),
                    cv2.FONT_HERSHEY_DUPLEX, 1.0, (255, 255, 255), 2)

    return frame


def spin_bg(node, stop_ev):
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    while not stop_ev.is_set() and rclpy.ok():
        ex.spin_once(timeout_sec=0.02)


def main():
    ap = argparse.ArgumentParser()
    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
    ap.add_argument('--camera',   default='rtsp://192.168.1.120:5005/routecam')
    ap.add_argument('--out',      default=f'/tmp/semantic_rec_{ts}.mp4')
    ap.add_argument('--duration', type=float, default=120)
    ap.add_argument('--fps',      type=float, default=15.0)
    ap.add_argument('--width',    type=int,   default=1280)
    ap.add_argument('--height',   type=int,   default=720)
    args = ap.parse_args()

    rclpy.init()
    node = RecorderNode()
    stop_ev = threading.Event()
    spin_th = threading.Thread(target=spin_bg, args=(node, stop_ev), daemon=True)
    spin_th.start()

    # HOG
    hog = cv2.HOGDescriptor()
    hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    # Camera
    print(f'Opening camera: {args.camera}')
    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
    if not cap.isOpened():
        print('ERROR: Cannot open camera', file=sys.stderr)
        stop_ev.set(); rclpy.shutdown(); return 1

    # Detect actual frame size
    ret, probe = cap.read()
    if ret:
        fh, fw = probe.shape[:2]
    else:
        fw, fh = args.width, args.height
    print(f'Frame size: {fw}x{fh}  → output: {fw}x{fh}')

    # VideoWriter
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    out_wri = cv2.VideoWriter(args.out, fourcc, args.fps, (fw, fh))
    if not out_wri.isOpened():
        print('ERROR: Cannot open VideoWriter', file=sys.stderr)
        stop_ev.set(); rclpy.shutdown(); return 1

    # CSV log
    csv_path = args.out.replace('.mp4', '.csv')
    csv_f = open(csv_path, 'w', newline='')
    csv_w = csv.writer(csv_f)
    csv_w.writerow(['t','odom_v','drive_mode','actual_v','sem_limit','sem_label',
                    'would_cap','cap_delta','n_persons'])

    print(f'Recording → {args.out}')
    print(f'Duration: {args.duration}s  FPS: {args.fps}')
    print('Move the robot now!')

    t0 = time.time()
    frame_interval = 1.0 / args.fps
    next_frame = time.time()
    frames_written = 0

    try:
        while rclpy.ok():
            now = time.time()
            elapsed = now - t0
            if args.duration > 0 and elapsed >= args.duration:
                break

            ret, frame = cap.read()
            if not ret:
                print(f'[{elapsed:.0f}s] Camera lost, reconnecting...')
                cap.release()
                time.sleep(1.0)
                cap = cv2.VideoCapture(args.camera)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
                continue

            # Throttle to target FPS
            if now < next_frame:
                continue
            next_frame = now + frame_interval

            state = node.snapshot()

            # HOG on small frame for speed
            small = cv2.resize(frame, (fw // 2, fh // 2))
            gray  = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            rects, weights = hog.detectMultiScale(
                gray, winStride=(8, 8), padding=(4, 4), scale=1.05)
            n_persons = len(rects)

            annotated = draw_overlay(frame.copy(), state, elapsed, hog)
            out_wri.write(annotated)
            frames_written += 1

            # CSV row
            sem_limit = state['sem_limit']
            actual_v  = state['actual_v']
            would_cap = sem_limit < actual_v - 0.05 and actual_v > 0.1
            csv_w.writerow([
                round(elapsed, 2), round(state['odom_v'], 3),
                state['drive_mode'], round(actual_v, 3),
                round(sem_limit, 3), state['sem_label'],
                would_cap, round(actual_v - sem_limit, 3) if would_cap else 0.0,
                n_persons
            ])

            # Console
            if frames_written % int(args.fps * 5) == 0:
                label = state['sem_label'].split(':')[0]
                print(f'[{elapsed:6.1f}s] {state["drive_mode"]:4s} '
                      f'odom={state["odom_v"]:+.2f}  sem={sem_limit:.2f}m/s [{label}] '
                      f'persons={n_persons}  frames={frames_written}')

    except KeyboardInterrupt:
        print('\nInterrupted by user')
    finally:
        stop_ev.set()
        cap.release()
        out_wri.release()
        csv_f.flush(); csv_f.close()
        node.destroy_node()
        rclpy.shutdown()

    # Summary
    total = time.time() - t0
    print(f'\n=== Done ===')
    print(f'Duration : {total:.0f}s')
    print(f'Frames   : {frames_written}  ({frames_written/total:.1f} fps actual)')
    print(f'Video    : {args.out}')
    print(f'CSV      : {csv_path}')
    size_mb = os.path.getsize(args.out) / 1e6 if os.path.exists(args.out) else 0
    print(f'File size: {size_mb:.1f} MB')


if __name__ == '__main__':
    main()
