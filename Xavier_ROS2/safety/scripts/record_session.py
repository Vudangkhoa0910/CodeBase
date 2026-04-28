#!/usr/bin/env python3
"""
record_session.py — Lightweight session recorder cho robot

Ghi đồng thời:
  1. Video từ RTSP camera (ffmpeg stream-copy, KHÔNG decode, gần như zero CPU)
  2. CSV các topic ROS2: /cmd_vel, /odom, /drive_state, /sonar_*

Hoàn toàn KHÔNG chạy AI, KHÔNG ảnh hưởng hiệu năng robot.
Sau đó xử lý offline trên Mac.

Output: /docker_volume/data/semantic_safety/results/<SESSION>/
  video.mp4     — raw HEVC stream
  topics.csv    — timestamp, odom_v, drive_mode, cmd_v, sonar_front, sonar_*
  session.json  — metadata

Usage:
  python3 record_session.py [--duration 120] [--session my_session]
  python3 record_session.py --cameras 120,121,123 --duration 180
"""

import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from cargobot_msgs.msg import DriveState

# ── Config ────────────────────────────────────────────────────────────────────
OUT_BASE      = '/docker_volume/data/semantic_safety/results'
CAMERA_BASE   = 'rtsp://192.168.1.{ip}:5005/routecam'
DEFAULT_CAMS  = ['120', '121', '123', '124']   # thử lần lượt, dùng cái đầu tiên OK
DRIVE_MODES   = {0: 'IDLE', 1: 'AP', 2: 'RC', 3: 'JOY'}

# ── ROS subscriber ─────────────────────────────────────────────────────────────
class TopicLogger(Node):
    def __init__(self, csv_path: str):
        super().__init__('session_recorder')
        self._lock   = threading.Lock()
        self._t0     = time.time()
        self._state  = dict(odom_v=0.0, cmd_v=0.0, drive_mode=-1,
                            sonar_fl=9.9, sonar_fr=9.9, sonar_bl=9.9, sonar_br=9.9)

        # Subscriptions
        self.create_subscription(Odometry,   '/odom',         self._cb_odom,   10)
        self.create_subscription(Twist,      '/cmd_vel',      self._cb_cmd,    10)
        self.create_subscription(DriveState, '/drive_state',  self._cb_drive,  10)
        # Sonars
        for topic, key in [
            ('/sonar_front_left',  'sonar_fl'),
            ('/sonar_front_right', 'sonar_fr'),
            ('/sonar_back_left',   'sonar_bl'),
            ('/sonar_back_right',  'sonar_br'),
        ]:
            # Use closure to capture key
            self.create_subscription(Float32, topic,
                lambda msg, k=key: self._cb_sonar(msg, k), 10)

        # CSV
        self._f = open(csv_path, 'w', newline='')
        self._w = csv.writer(self._f)
        self._w.writerow(['t_s', 'odom_v', 'cmd_v', 'drive_mode',
                          'sonar_fl', 'sonar_fr', 'sonar_bl', 'sonar_br'])
        self._rows = 0
        self.create_timer(0.1, self._tick)   # 10 Hz

    def _cb_odom(self, m):
        with self._lock: self._state['odom_v'] = round(m.twist.twist.linear.x, 4)

    def _cb_cmd(self, m):
        with self._lock: self._state['cmd_v']  = round(m.linear.x, 4)

    def _cb_drive(self, m):
        with self._lock: self._state['drive_mode'] = m.drive_mode_state

    def _cb_sonar(self, m, key):
        with self._lock: self._state[key] = round(float(m.data), 3)

    def _tick(self):
        with self._lock:
            s = dict(self._state)
            t = round(time.time() - self._t0, 3)
        mode_str = DRIVE_MODES.get(s['drive_mode'], str(s['drive_mode']))
        self._w.writerow([t, s['odom_v'], s['cmd_v'], mode_str,
                          s['sonar_fl'], s['sonar_fr'], s['sonar_bl'], s['sonar_br']])
        self._rows += 1
        if self._rows % 100 == 0:
            speed = abs(s['odom_v'])
            icon  = '>>>' if speed > 0.2 else '   '
            print(f'  {icon} t={t:6.1f}s  mode={mode_str:4s}  '
                  f'v={s["odom_v"]:+.2f}m/s  sonar_f=[{s["sonar_fl"]:.2f},{s["sonar_fr"]:.2f}]',
                  flush=True)

    def flush_close(self):
        self._f.flush(); self._f.close()
        return self._rows


# ── Video recorder via ffmpeg ─────────────────────────────────────────────────
def probe_camera(cameras: list[str]) -> str | None:
    """Try each camera IP, return first reachable RTSP URL."""
    import socket
    for ip in cameras:
        url = CAMERA_BASE.format(ip=ip)
        try:
            host = f'192.168.1.{ip}'
            s = socket.create_connection((host, 5005), timeout=2)
            s.close()
            print(f'  Camera reachable: {url}')
            return url
        except OSError:
            print(f'  Camera unreachable: 192.168.1.{ip}:5005')
    return None


def start_ffmpeg(rtsp_url: str, out_path: str, duration: float) -> subprocess.Popen:
    """
    Stream-copy HEVC from RTSP to MP4.
    -c copy: NO decode/encode → ~0% CPU, just mux.
    """
    cmd = [
        'ffmpeg', '-y',
        '-rtsp_transport', 'tcp',
        '-i', rtsp_url,
        '-t', str(int(duration)),
        '-c', 'copy',          # stream copy — zero CPU
        '-movflags', '+faststart',
        out_path
    ]
    print(f'  ffmpeg: {" ".join(cmd)}')
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,    # capture errors only
        text=True
    )
    return proc


# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description='Lightweight session recorder')
    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
    ap.add_argument('--session',  default=f'session_{ts}',
                    help='Session name (becomes output folder name)')
    ap.add_argument('--duration', type=float, default=120,
                    help='Recording duration in seconds')
    ap.add_argument('--cameras',  default=','.join(DEFAULT_CAMS),
                    help='Camera IPs to try (comma-separated)')
    ap.add_argument('--no-video', action='store_true',
                    help='Skip video, only record topics CSV')
    args = ap.parse_args()

    cam_ips   = [c.strip() for c in args.cameras.split(',')]
    out_dir   = os.path.join(OUT_BASE, args.session)
    os.makedirs(out_dir, exist_ok=True)

    video_path = os.path.join(out_dir, 'video.mp4')
    csv_path   = os.path.join(out_dir, 'topics.csv')
    meta_path  = os.path.join(out_dir, 'session.json')

    print(f'\n=== Session Recorder ===')
    print(f'Session  : {args.session}')
    print(f'Output   : {out_dir}')
    print(f'Duration : {args.duration}s')

    # ── Probe camera ──────────────────────────────────────────────────────────
    cam_url = None
    if not args.no_video:
        print('\n[1] Probing cameras...')
        cam_url = probe_camera(cam_ips)
        if cam_url is None:
            print('  WARNING: No camera reachable. Recording topics only.')
        else:
            print(f'  Using: {cam_url}')

    # ── Start ffmpeg (background, stream-copy) ─────────────────────────────
    ffmpeg_proc = None
    if cam_url:
        print('\n[2] Starting video recorder (ffmpeg stream-copy)...')
        ffmpeg_proc = start_ffmpeg(cam_url, video_path, args.duration + 5)
        time.sleep(1.5)
        if ffmpeg_proc.poll() is not None:
            err = ffmpeg_proc.stderr.read()
            print(f'  ERROR: ffmpeg exited early:\n{err}')
            ffmpeg_proc = None
        else:
            print(f'  ffmpeg PID={ffmpeg_proc.pid} running...')

    # ── Start ROS topic logger ─────────────────────────────────────────────
    print('\n[3] Starting ROS topic logger (10 Hz)...')
    rclpy.init()
    node = TopicLogger(csv_path)

    stop_ev = threading.Event()
    def spin_worker():
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(node)
        try:
            while not stop_ev.is_set() and rclpy.ok():
                ex.spin_once(timeout_sec=0.02)
        except Exception:
            pass

    spin_th = threading.Thread(target=spin_worker, daemon=True)
    spin_th.start()
    print(f'  Topic logger started → {csv_path}')

    # ── Record ─────────────────────────────────────────────────────────────
    print(f'\n[4] Recording {args.duration}s... (Ctrl+C to stop early)')
    print(f'    LEDE ROBOT ĐI NGAY BÂY GIỜ!\n')
    t0 = time.time()

    try:
        while time.time() - t0 < args.duration:
            remaining = args.duration - (time.time() - t0)
            if int(remaining) % 30 == 0 and remaining > 1:
                print(f'  [{time.time()-t0:.0f}s] {remaining:.0f}s remaining...',
                      flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print('\nStopped by user')

    elapsed = time.time() - t0

    # ── Stop ──────────────────────────────────────────────────────────────
    print('\n[5] Stopping...')
    stop_ev.set()
    rows = node.flush_close()
    node.destroy_node()
    rclpy.shutdown()
    spin_th.join(timeout=2)

    if ffmpeg_proc and ffmpeg_proc.poll() is None:
        ffmpeg_proc.send_signal(signal.SIGINT)
        try:
            ffmpeg_proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            ffmpeg_proc.kill()

    # ── Metadata ──────────────────────────────────────────────────────────
    video_size_mb = os.path.getsize(video_path) / 1e6 if os.path.exists(video_path) else 0
    meta = dict(
        session   = args.session,
        timestamp = datetime.now().isoformat(),
        duration_s= round(elapsed, 1),
        camera    = cam_url,
        video     = video_path,
        csv       = csv_path,
        csv_rows  = rows,
        video_mb  = round(video_size_mb, 1),
    )
    with open(meta_path, 'w') as f:
        json.dump(meta, f, indent=2)

    # ── Summary ───────────────────────────────────────────────────────────
    print('\n=== Done ===')
    print(f'Duration  : {elapsed:.0f}s')
    print(f'Topic rows: {rows}  ({rows/elapsed:.1f} Hz)')
    if os.path.exists(video_path):
        print(f'Video     : {video_path}  ({video_size_mb:.1f} MB)')
    print(f'CSV       : {csv_path}')
    print(f'Meta      : {meta_path}')
    print(f'\nTo copy to Mac:')
    print(f'  scp -r bulldog05:/home/bulldog05/docker_volume/data/semantic_safety/results/{args.session} ~/Working/AutoPilot/results/')


if __name__ == '__main__':
    main()
