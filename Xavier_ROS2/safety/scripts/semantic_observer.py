#!/usr/bin/env python3
"""
Semantic Observer — READ-ONLY, zero side effects.

Subscribes to existing topics, simulates what a Semantic Safety layer
WOULD publish, logs comparison to CSV. Does NOT publish anything.

Run:
    python3 semantic_observer.py [--log /tmp/sem_obs.csv]

Topics subscribed (read-only):
    /lidar2D_front_down  (LaserScan)
    /lidar2D_front_left  (LaserScan — vertical, side)
    /cmd_vel             (Twist — actual output)
    /odom                (Odometry — robot speed)
    /drive_state         (DriveState — current mode)

Output CSV columns:
    t, odom_v, lidar_down_min, lidar_left_min,
    actual_v_cmd, lidar_speed_limit,
    simulated_semantic_limit, sim_final_v,
    would_slow_down, slow_delta_mps, event_label
"""

import argparse
import csv
import os
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from cargobot_msgs.msg import DriveState

# ─── Safety constants (must match k_safety_and_motion_control_only_lidar.py) ──
ROBOT_WIDTH           = 0.7
STOP_DISTANCE         = 0.8
SLOWDOWN_DISTANCE_FWD = 4.0   # = LIDAR_MAX_RANGE - 0.5
MAX_SPEED_FORWARD     = 3.5
MAX_SAFETY_SPEED_FWD  = 2.0
SAFETY_REACT_TIME     = 0.5
LIDAR_MAX_RANGE       = 4.5

# ─── Vertical LiDAR geometry (lidar2D_front_left) ─────────────────────────────
# Sensor gắn đứng, quét mặt phẳng thẳng đứng song song với hướng chuyển động
# VERTICAL_LIDAR_LOWER_BOUND = 0.3m (mount height)
# VERTICAL_LIDAR_UPPER_BOUND = 1.0m (top of detection window incl. flag)
# H = height window = 0.7m
# boundary_array[i] = |H / cos(angle[i])| → filter readings outside window
# distance_array[i] = range[i] * sin(angle[i]) → horizontal forward distance
VERT_LIDAR_H          = 0.7    # = UPPER - LOWER = 1.0 - 0.3
LIDAR_DATA_RANGE_SHAPE = 228   # 180 degrees front half
LIDAR_MEDFILT_KERNEL   = 5
VERT_ANGLES = np.linspace(0, np.pi, LIDAR_DATA_RANGE_SHAPE)
VERT_BOUNDARY = np.abs(VERT_LIDAR_H / np.cos(VERT_ANGLES))

# ─── Semantic policy ───────────────────────────────────────────────────────────
# Zone definitions (front-down lidar measures straight-ahead distances)
# front_left lidar measures lateral/vertical — treats as side obstacle

def lidar_speed_limit(nearest_m, odom_v):
    """Replicate existing limit_forward_velocity() logic."""
    if nearest_m < STOP_DISTANCE:
        return 0.0
    limit_dist = STOP_DISTANCE + SAFETY_REACT_TIME * abs(odom_v)
    if nearest_m < SLOWDOWN_DISTANCE_FWD and limit_dist < SLOWDOWN_DISTANCE_FWD:
        clipped = np.clip(nearest_m, limit_dist, SLOWDOWN_DISTANCE_FWD)
        return (clipped - limit_dist) / (SLOWDOWN_DISTANCE_FWD - limit_dist) * MAX_SAFETY_SPEED_FWD
    return MAX_SPEED_FORWARD


class SemanticPolicy:
    """
    Stateless policy: (forward_dist_m, odom_v) → semantic_speed_limit.

    lidar_left_min = HORIZONTAL forward distance (after sin projection)
      — same distance metric safety node uses for STOP_DISTANCE comparison.
    lidar_down_min = raw range to ground (diagnostic only, not used here).

    Zone thresholds are WIDER than existing LiDAR thresholds to give
    semantic layer a chance to react BEFORE the hard LiDAR stop kicks in.
    """

    PERSON_REACTION_DIST  = 5.0   # m — start braking (vs lidar slowdown at 4.0m)
    PERSON_SLOW_DIST      = 2.5   # m — slow to PERSON_SLOW_SPEED
    PERSON_STOP_DIST      = 1.2   # m — crawl (vs lidar hard stop at 0.8m)
    PERSON_SLOW_SPEED     = 1.0   # m/s
    PERSON_CRAWL_SPEED    = 0.3   # m/s

    @staticmethod
    def compute(forward_dist_m: float, odom_v: float) -> tuple:
        """
        Returns (semantic_limit_mps, event_label).
        Operates only on forward obstacle distance.
        """
        d = forward_dist_m

        if d < SemanticPolicy.PERSON_STOP_DIST:
            return SemanticPolicy.PERSON_CRAWL_SPEED, "sem_crawl_zone"
        if d < SemanticPolicy.PERSON_SLOW_DIST:
            t = (d - SemanticPolicy.PERSON_STOP_DIST) / \
                (SemanticPolicy.PERSON_SLOW_DIST - SemanticPolicy.PERSON_STOP_DIST)
            v = SemanticPolicy.PERSON_CRAWL_SPEED + \
                t * (SemanticPolicy.PERSON_SLOW_SPEED - SemanticPolicy.PERSON_CRAWL_SPEED)
            return v, "sem_slow_zone"
        if d < SemanticPolicy.PERSON_REACTION_DIST:
            t = (d - SemanticPolicy.PERSON_SLOW_DIST) / \
                (SemanticPolicy.PERSON_REACTION_DIST - SemanticPolicy.PERSON_SLOW_DIST)
            v = SemanticPolicy.PERSON_SLOW_SPEED + \
                t * (MAX_SPEED_FORWARD - SemanticPolicy.PERSON_SLOW_SPEED)
            return min(v, MAX_SPEED_FORWARD), "sem_reaction_zone"

        return MAX_SPEED_FORWARD, "clear"


# ─── Observer node ─────────────────────────────────────────────────────────────

class SemanticObserver(Node):
    def __init__(self, log_path: str):
        super().__init__('semantic_observer')

        self._lidar_down_min  = LIDAR_MAX_RANGE
        self._lidar_left_min  = LIDAR_MAX_RANGE
        self._odom_v          = 0.0
        self._cmd_vel         = 0.0
        self._drive_mode      = -1

        self._lock = threading.Lock()
        self._rows = deque(maxlen=50000)

        self.create_subscription(LaserScan, '/lidar2D_front_down',
                                 self._cb_lidar_down, 10)
        self.create_subscription(LaserScan, '/lidar2D_front_left',
                                 self._cb_lidar_left, 10)
        self.create_subscription(Twist,     '/cmd_vel',
                                 self._cb_cmd, 10)
        self.create_subscription(Odometry,  '/odom',
                                 self._cb_odom, 10)
        self.create_subscription(DriveState, '/drive_state',
                                 self._cb_drive, 10)

        # Log at 10 Hz
        self._csv_path = log_path
        self._csv_file = open(log_path, 'w', newline='')
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow([
            't', 'odom_v', 'lidar_fwd_horiz', 'lidar_down_raw',
            'actual_v_cmd', 'lidar_speed_limit',
            'sem_limit', 'sim_final_v',
            'would_slow_down', 'slow_delta_mps', 'event_label', 'drive_mode'
        ])

        self._t0 = time.time()
        self.create_timer(0.1, self._log_tick)   # 10 Hz logging
        self.get_logger().info(f'SemanticObserver started. Logging to {log_path}')

    # ── LiDAR callbacks ────────────────────────────────────────────────────────

    def _raw_min(self, msg: LaserScan) -> float:
        """Raw range minimum (for lidar_down diagnostic only)."""
        r = np.array(msg.ranges, dtype=np.float32)
        r[~np.isfinite(r)] = LIDAR_MAX_RANGE
        r[r > LIDAR_MAX_RANGE] = LIDAR_MAX_RANGE
        r[r < 0.05] = LIDAR_MAX_RANGE
        valid = r[r < LIDAR_MAX_RANGE]
        return float(np.min(valid)) if len(valid) > 0 else LIDAR_MAX_RANGE

    def _vertical_lidar_min(self, msg: LaserScan) -> float:
        """
        Replicates VerticalLaserScanHandler processing in k_safety node:
        1. Normalize ranges array to 228 pts (180° front half)
        2. Apply boundary filter: remove readings outside vertical window
        3. Project to horizontal distance: range * sin(angle)
        4. Return min horizontal distance
        """
        from scipy.signal import medfilt
        r = np.array(msg.ranges, dtype=np.float32)
        r = np.round(r, 3)
        r[~np.isfinite(r)] = LIDAR_MAX_RANGE
        r[r > LIDAR_MAX_RANGE] = LIDAR_MAX_RANGE
        # Remove noise: values below 0.1m set to LIDAR_MAX_RANGE
        r[r < 0.1] = LIDAR_MAX_RANGE

        if r.size < LIDAR_DATA_RANGE_SHAPE:
            return LIDAR_MAX_RANGE

        # Take front 180° (same reconstruction as safety node)
        first_part = r[:LIDAR_DATA_RANGE_SHAPE // 2]
        last_part  = r[-(LIDAR_DATA_RANGE_SHAPE // 2):]
        reshaped = np.concatenate((last_part, first_part))
        filtered = medfilt(reshaped, kernel_size=LIDAR_MEDFILT_KERNEL)

        # Boundary filter: readings outside vertical window → 0
        filtered[filtered > VERT_BOUNDARY] = 0.0

        # Project to horizontal distance
        horiz = filtered * np.sin(VERT_ANGLES)
        valid = horiz[horiz > 0.0]
        return float(np.min(valid)) if len(valid) > 0 else LIDAR_MAX_RANGE

    def _cb_lidar_down(self, msg):
        with self._lock:
            self._lidar_down_min = self._raw_min(msg)

    def _cb_lidar_left(self, msg):
        with self._lock:
            self._lidar_left_min = self._vertical_lidar_min(msg)

    def _cb_cmd(self, msg):
        with self._lock:
            self._cmd_vel = msg.linear.x

    def _cb_odom(self, msg):
        with self._lock:
            self._odom_v = msg.twist.twist.linear.x

    def _cb_drive(self, msg):
        with self._lock:
            self._drive_mode = msg.drive_mode_state

    # ── Logging tick ───────────────────────────────────────────────────────────

    def _log_tick(self):
        with self._lock:
            t           = round(time.time() - self._t0, 3)
            odom_v      = self._odom_v
            fwd_dist    = self._lidar_left_min   # horizontal forward distance (vertical lidar projected)
            down_raw    = self._lidar_down_min   # raw ground range (diagnostic)
            actual_v    = self._cmd_vel
            mode        = self._drive_mode

        # Simulate what existing safety logic gives (uses fwd_dist same as safety node)
        lidar_lim = lidar_speed_limit(fwd_dist, odom_v)

        # Simulate semantic layer on top
        sem_lim, label = SemanticPolicy.compute(fwd_dist, odom_v)

        # Parallel channel: final = min(lidar_limit, semantic_limit)
        sim_final = min(lidar_lim, sem_lim)

        would_slow = sim_final < actual_v
        delta = round(actual_v - sim_final, 3) if would_slow else 0.0

        self._csv.writerow([
            t, round(odom_v, 3), round(fwd_dist, 3), round(down_raw, 3),
            round(actual_v, 3), round(lidar_lim, 3),
            round(sem_lim, 3), round(sim_final, 3),
            would_slow, delta, label, mode
        ])

        # Print summary every 2s (20 ticks)
        if not hasattr(self, '_tick_ctr'):
            self._tick_ctr = 0
        self._tick_ctr += 1
        if self._tick_ctr % 20 == 0:
            color = '\033[93m' if would_slow else '\033[92m'  # yellow / green
            reset = '\033[0m'
            slowinfo = f'  WOULD_SLOW by {delta:.2f} m/s [{label}]' if would_slow else ''
            print(f'{color}t={t:7.1f}s | odom={odom_v:+.2f} | fwd={fwd_dist:.2f}m gnd={down_raw:.2f}m | '
                  f'actual_v={actual_v:.2f} | lidar_lim={lidar_lim:.2f} | sem_lim={sem_lim:.2f} | '
                  f'sim_final={sim_final:.2f}{slowinfo}{reset}')

    def shutdown(self):
        self._csv_file.flush()
        self._csv_file.close()
        row_count = self._tick_ctr if hasattr(self, '_tick_ctr') else 0
        self.get_logger().info(f'Observer stopped. {row_count*10} samples → {self._csv_path}')


# ─── Main ──────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description='Semantic Safety Observer (read-only)')
    parser.add_argument('--log', default='/tmp/semantic_obs.csv',
                        help='CSV output path')
    parser.add_argument('--duration', type=float, default=0,
                        help='Run for N seconds then exit (0 = run until Ctrl+C)')
    args = parser.parse_args()

    rclpy.init()
    node = SemanticObserver(args.log)

    try:
        if args.duration > 0:
            end_time = time.time() + args.duration
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(node)
            while rclpy.ok() and time.time() < end_time:
                executor.spin_once(timeout_sec=0.05)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()

    # Print summary stats from CSV
    print('\n=== Summary ===')
    try:
        import csv as _csv
        rows = []
        with open(args.log) as f:
            for row in _csv.DictReader(f):
                rows.append(row)
        if rows:
            would_slow = sum(1 for r in rows if r['would_slow_down'] == 'True')
            total = len(rows)
            labels = {}
            for r in rows:
                lbl = r['event_label']
                labels[lbl] = labels.get(lbl, 0) + 1
            deltas = [float(r['slow_delta_mps']) for r in rows if r['would_slow_down'] == 'True']
            print(f'Total samples    : {total} ({total/10:.0f}s)')
            print(f'Would slow down  : {would_slow}/{total} ({100*would_slow/total:.1f}%)')
            if deltas:
                print(f'Avg slow delta   : {sum(deltas)/len(deltas):.3f} m/s')
                print(f'Max slow delta   : {max(deltas):.3f} m/s')
            print('Event breakdown  :')
            for lbl, cnt in sorted(labels.items(), key=lambda x: -x[1]):
                print(f'  {lbl:30s}: {cnt:5d} ({100*cnt/total:.1f}%)')
    except Exception as e:
        print(f'Could not summarize: {e}')


if __name__ == '__main__':
    main()
