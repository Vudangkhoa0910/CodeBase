#!/usr/bin/env python3
"""
parallel_logger.py — Ghi song song actual cmd_vel vs semantic_speed_limit

KHÔNG thay đổi bất kỳ thứ gì trên robot.
Chỉ subscribe và log:
  - /cmd_vel           (actual, do k_safety publish)
  - /semantic_speed_limit  (do semantic_safety_node publish)
  - /semantic_safety_status
  - /odom
  - /drive_state

Output CSV: /tmp/parallel_log_<timestamp>.csv

Columns:
  t, odom_v, drive_mode,
  actual_v,            ← k_safety output
  semantic_limit,      ← semantic_safety_node output
  status_label,        ← CLEAR / REACT / SLOW / CRAWL / STOP
  would_cap,           ← True nếu semantic_limit < actual_v
  cap_delta_mps,       ← actual_v - semantic_limit (khi would_cap)
  sem_age_s            ← tuổi của message semantic_limit

Chạy:
  python3 parallel_logger.py [--duration 120] [--log /tmp/parallel_log.csv]
"""

import argparse
import csv
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from cargobot_msgs.msg import DriveState

DRIVE_MODE_NAMES = {0: "IDLE", 1: "AP_MODE", 2: "RC_MODE", 3: "JOYSTICK_MODE"}
NO_DATA = float('nan')


class ParallelLogger(Node):

    def __init__(self, log_path: str):
        super().__init__('parallel_logger')

        self._lock = threading.Lock()

        # State
        self._odom_v         = 0.0
        self._drive_mode     = -1
        self._actual_v       = 0.0
        self._semantic_limit = NO_DATA   # NaN = node not running yet
        self._semantic_label = "no_semantic_node"
        self._semantic_stamp = 0.0

        # Subscriptions
        self.create_subscription(Twist,     '/cmd_vel',                 self._cb_cmd,      10)
        self.create_subscription(Odometry,  '/odom',                    self._cb_odom,     10)
        self.create_subscription(DriveState,'/drive_state',             self._cb_drive,    10)
        self.create_subscription(Float32,   '/semantic_speed_limit',    self._cb_sem,      10)
        self.create_subscription(String,    '/semantic_safety_status',  self._cb_status,   10)

        # CSV
        self._log_path = log_path
        self._f = open(log_path, 'w', newline='')
        self._w = csv.writer(self._f)
        self._w.writerow([
            't', 'odom_v', 'drive_mode_name',
            'actual_v', 'semantic_limit', 'status_label',
            'would_cap', 'cap_delta_mps', 'sem_age_s'
        ])

        self._t0 = time.time()
        self._tick_ctr = 0
        self.create_timer(0.1, self._tick)   # 10 Hz log
        self.get_logger().info(f'ParallelLogger → {log_path}')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def _cb_cmd(self, msg):
        with self._lock:
            self._actual_v = msg.linear.x

    def _cb_odom(self, msg):
        with self._lock:
            self._odom_v = msg.twist.twist.linear.x

    def _cb_drive(self, msg):
        with self._lock:
            self._drive_mode = msg.drive_mode_state

    def _cb_sem(self, msg):
        with self._lock:
            self._semantic_limit = float(msg.data)
            self._semantic_stamp = time.time()

    def _cb_status(self, msg):
        with self._lock:
            # Format: "LABEL:speed"  e.g. "SLOW:1.00"
            self._semantic_label = msg.data.split(':')[0] if msg.data else ''

    # ── Log tick ───────────────────────────────────────────────────────────────

    def _tick(self):
        with self._lock:
            t         = round(time.time() - self._t0, 3)
            odom_v    = self._odom_v
            mode      = DRIVE_MODE_NAMES.get(self._drive_mode, str(self._drive_mode))
            actual_v  = self._actual_v
            sem_lim   = self._semantic_limit
            label     = self._semantic_label
            sem_age   = round(time.time() - self._semantic_stamp, 2) if self._semantic_stamp > 0 else None

        sem_lim_str = f'{sem_lim:.3f}' if sem_lim == sem_lim else 'N/A'  # NaN check

        if sem_lim == sem_lim and actual_v > 0.01:  # has semantic data and moving
            would_cap = sem_lim < actual_v
            cap_delta = round(actual_v - sem_lim, 3) if would_cap else 0.0
        else:
            would_cap = False
            cap_delta = 0.0

        self._w.writerow([
            t, round(odom_v, 3), mode,
            round(actual_v, 3),
            sem_lim_str, label,
            would_cap, cap_delta,
            sem_age if sem_age is not None else 'N/A'
        ])

        # Console print every 2s
        self._tick_ctr += 1
        if self._tick_ctr % 20 == 0:
            sem_str = f'{sem_lim:.2f}m/s' if sem_lim == sem_lim else 'N/A (node offline)'
            if would_cap:
                print(f'\033[93mt={t:7.1f}s | {mode} odom={odom_v:+.2f} actual={actual_v:.2f} '
                      f'| semantic={sem_str} [{label}]  *** WOULD CAP -{cap_delta:.2f}m/s ***\033[0m')
            else:
                print(f'\033[92mt={t:7.1f}s | {mode} odom={odom_v:+.2f} actual={actual_v:.2f} '
                      f'| semantic={sem_str} [{label}]\033[0m')

    def shutdown(self):
        self._f.flush()
        self._f.close()
        self.get_logger().info(f'Log saved: {self._log_path} ({self._tick_ctr} rows)')


def main():
    parser = argparse.ArgumentParser(description='Parallel logger: actual vs semantic speed limit')
    ts = time.strftime('%Y%m%d_%H%M%S')
    parser.add_argument('--log',      default=f'/tmp/parallel_log_{ts}.csv')
    parser.add_argument('--duration', type=float, default=0,
                        help='Run N seconds then exit (0=until Ctrl+C)')
    args = parser.parse_args()

    rclpy.init()
    node = ParallelLogger(args.log)

    try:
        if args.duration > 0:
            deadline = time.time() + args.duration
            ex = rclpy.executors.SingleThreadedExecutor()
            ex.add_node(node)
            while rclpy.ok() and time.time() < deadline:
                ex.spin_once(timeout_sec=0.05)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    # Summary stats
    print('\n=== Summary ===')
    try:
        rows = []
        with open(args.log) as f:
            for r in csv.DictReader(f):
                rows.append(r)
        if not rows:
            print('No data')
            return

        total = len(rows)
        moving = [r for r in rows if float(r['actual_v']) > 0.1]
        with_sem = [r for r in rows if r['semantic_limit'] not in ('N/A', '')]
        would_cap = [r for r in with_sem if r['would_cap'] == 'True']
        deltas = [float(r['cap_delta_mps']) for r in would_cap]

        print(f'Duration             : {total/10:.0f}s ({total} rows)')
        print(f'Moving samples       : {len(moving)}/{total} ({100*len(moving)/total:.0f}%)')
        print(f'Semantic node active : {len(with_sem)}/{total} ({100*len(with_sem)/total:.0f}%)')
        if with_sem:
            print(f'Would-cap events     : {len(would_cap)}/{len(with_sem)} ({100*len(would_cap)/len(with_sem):.0f}%)')
        if deltas:
            print(f'Avg cap delta        : {sum(deltas)/len(deltas):.3f} m/s')
            print(f'Max cap delta        : {max(deltas):.3f} m/s')

        from collections import Counter
        labels = Counter(r['status_label'] for r in with_sem)
        print('\nSemantic label breakdown:')
        for lbl, cnt in labels.most_common():
            print(f'  {lbl:30s}: {cnt:5d} ({100*cnt/len(with_sem):.0f}%)')
    except Exception as e:
        print(f'Summary error: {e}')


if __name__ == '__main__':
    main()
