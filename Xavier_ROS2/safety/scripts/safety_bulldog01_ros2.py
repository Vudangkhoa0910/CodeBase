#!/usr/bin/env python3
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
Safety Node for Bulldog01 ROS2 - PORT CHÍNH XÁC TỪ ROS1

Pipeline:
  ldlidar_stl_ros2 → laser_multi_merger → laser_filtered_medfilt → safety_bulldog01_ros2

NOTE: No internal temporal filter in this node.
The laser scan is already spatially pre-filtered by laser_filtered_medfilt
(scipy medfilt kernel=5). Adding temporal filtering on top caused oscillating
obstacle detection (1 beam → filtered out → full speed → 2 beams → brake → JERK).
ROS1 safety.py has NO internal filter either.

Subscribes:
  /filtered/laser_scan/topic (LaserScan)
  /sonar/* (Range)
  /odom (Odometry)

Publishes:
  /safety_limit_speed (cargobot_msgs/Safety)
  /laser_scan/* (LaserScan) - sonar converted to LaserScan for visualization
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from sensor_msgs.msg import Range, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from cargobot_msgs.msg import Safety


# === ROBOT PARAMETERS (GIỐNG ROS1) ===
ROBOT_WIDTH = 0.6   # meters
ROBOT_LENGTH = 0.8  # meters

# === SPEED LIMITS (GIỐNG ROS1) ===
V_MAX = 4.1  # m/s (forward/backward max)
W_MAX = 1.0  # rad/s (angular max)

# === SAFETY DISTANCES (GIỐNG ROS1) ===
DISTANCE_STOP_FORWARD = 0.2
DISTANCE_STOP_BACKWARD = 0.2
DISTANCE_STOP_LEFT = 0.2
DISTANCE_STOP_RIGHT = 0.2

DISTANCE_LIMIT_FORWARD = 4.0
DISTANCE_LIMIT_BACKWARD = 4.0
DISTANCE_LIMIT_LEFT = 2.0
DISTANCE_LIMIT_RIGHT = 2.0

# === DECELERATION (GIỐNG ROS1) ===
DECELERATION_ACCEL = 1.0  # m/s^2
TIME_REACTION = 0.1  # seconds

# NOTE: NO internal filtering in safety node — the scan is already
# spatially filtered by laser_filtered_medfilt (kernel=5) upstream.
# Adding temporal filtering here caused oscillation (jerk) because
# single-beam detections were intermittently suppressed → speed jumped
# 0 ↔ V_MAX every few frames. ROS1 safety.py has NO internal filter.


class Rectangle:
    """Định nghĩa vùng an toàn hình chữ nhật quanh robot (GIỐNG ROS1)"""
    def __init__(self, x_min, y_min, x_max, y_max):
        self.x_min = x_min
        self.y_min = y_min
        self.x_max = x_max
        self.y_max = y_max


class SafetyBulldog01Node(Node):
    """
    Safety node for Bulldog01 - PORT CHÍNH XÁC TỪ ROS1.
    """
    
    def __init__(self):
        super().__init__('safety_bulldog01')
        
        # === SAFETY ZONES (GIỐNG HỆT ROS1) ===
        self.rectangle_stop_backward = Rectangle(
            y_min=-ROBOT_WIDTH/2 - 0.2,
            x_min=-(ROBOT_LENGTH/2 + float("inf")),
            y_max=ROBOT_WIDTH/2 + DISTANCE_STOP_RIGHT,
            x_max=-ROBOT_LENGTH/2
        )
        self.rectangle_stop_forward = Rectangle(
            y_min=-ROBOT_WIDTH/2 - DISTANCE_STOP_LEFT,
            x_min=ROBOT_LENGTH/2 - 0.2,
            y_max=ROBOT_WIDTH/2 + DISTANCE_STOP_RIGHT,
            x_max=ROBOT_LENGTH/2 + float("inf")
        )
        self.rectangle_stop_left = Rectangle(
            y_min=-ROBOT_WIDTH/2 - float("inf"),
            x_min=-ROBOT_LENGTH/2,
            y_max=-ROBOT_WIDTH/2,
            x_max=ROBOT_LENGTH/2
        )
        self.rectangle_stop_right = Rectangle(
            y_min=ROBOT_WIDTH/2,
            x_min=-ROBOT_LENGTH/2,
            y_max=ROBOT_WIDTH/2 + float("inf"),
            x_max=ROBOT_LENGTH/2
        )
        
        # === STATE VARIABLES (GIỐNG ROS1) ===
        self.xy_coordinates = np.empty((0, 2), dtype=np.float64)
        self.laser_scan_data = []
        self.safety_msg = Safety()
        self.odom_msg = Odometry()
        
        # === SONAR LaserScan MESSAGES ===
        self.laser_scan_sonar_front_upL_msg = self._laserscan_msg("sonar_front_upL_link")
        self.laser_scan_sonar_front_upR_msg = self._laserscan_msg("sonar_front_upR_link")
        self.laser_scan_sonar_front_downL_msg = self._laserscan_msg("sonar_front_downL_link")
        self.laser_scan_sonar_front_downR_msg = self._laserscan_msg("sonar_front_downR_link")
        self.laser_scan_sonar_front_down_msg = self._laserscan_msg("sonar_front_down_link")
        self.laser_scan_sonar_back_msg = self._laserscan_msg("sonar_back_link")
        self.laser_scan_sonar_left_msg = self._laserscan_msg("sonar_left_link")
        self.laser_scan_sonar_right_msg = self._laserscan_msg("sonar_right_link")
        
        # === SUBSCRIBERS (GIỐNG ROS1) ===
        self.create_subscription(Range, '/sonar/front_upL', self.cb_status_front_upL, 1)
        self.create_subscription(Range, '/sonar/front_upR', self.cb_status_front_upR, 1)
        self.create_subscription(Range, '/sonar/front_downL', self.cb_status_front_downL, 1)
        self.create_subscription(Range, '/sonar/front_downR', self.cb_status_front_downR, 1)
        self.create_subscription(Range, '/sonar/front_down', self.cb_status_front_down, 1)
        self.create_subscription(Range, '/sonar/back', self.cb_status_back, 1)
        self.create_subscription(Range, '/sonar/left', self.cb_status_left, 1)
        self.create_subscription(Range, '/sonar/right', self.cb_status_right, 1)

        # Filtered laser scan
        self.create_subscription(LaserScan, '/filtered/laser_scan/topic', self.laser_scan_callback, 1)

        # Odometry
        self.create_subscription(Odometry, '/odom', self.odom_callback, 1)
        
        # === PUBLISHERS (GIỐNG ROS1) ===
        self.pub_safety = self.create_publisher(Safety, '/safety_limit_speed', 10)
        
        self.laser_scan_front_upL_pub = self.create_publisher(LaserScan, '/laser_scan/front_sonar_upL', 10)
        self.laser_scan_front_upR_pub = self.create_publisher(LaserScan, '/laser_scan/front_sonar_upR', 10)
        self.laser_scan_front_downL_pub = self.create_publisher(LaserScan, '/laser_scan/front_sonar_downL', 10)
        self.laser_scan_front_downR_pub = self.create_publisher(LaserScan, '/laser_scan/front_sonar_downR', 10)
        self.laser_scan_front_down_pub = self.create_publisher(LaserScan, '/laser_scan/front_sonar_down', 10)
        self.laser_scan_back_pub = self.create_publisher(LaserScan, '/laser_scan/back', 10)
        self.laser_scan_left_pub = self.create_publisher(LaserScan, '/laser_scan/sonar_left', 10)
        self.laser_scan_right_pub = self.create_publisher(LaserScan, '/laser_scan/sonar_right', 10)
        
        # === TIMER (10Hz - reduced from 20Hz for CPU optimization) ===
        # 10Hz is sufficient for safety monitoring while saving ~50% CPU
        self.timer = self.create_timer(0.1, self.spin_callback)
        
        self.get_logger().info('Safety Bulldog01 Node initialized - ROS1 COMPATIBLE')
    
    def odom_callback(self, msg: Odometry):
        self.odom_msg = msg
    
    def is_point_inside_rectangle(self, rectangle: Rectangle, points_xy: np.ndarray):
        """Vectorized: kiểm tra điểm nào trong vùng an toàn.
        points_xy: np.ndarray shape (N, 2) hoặc empty.
        Trả về (inside_flag, min_abs_x, min_abs_y) — giống ROS1.
        """
        if len(points_xy) == 0:
            return False, float("inf"), float("inf")

        x = points_xy[:, 0]
        y = points_xy[:, 1]

        mask = (
            (x >= rectangle.x_min) & (x <= rectangle.x_max) &
            (y >= rectangle.y_min) & (y <= rectangle.y_max)
        )

        if not np.any(mask):
            return False, float("inf"), float("inf")

        abs_x = np.abs(x[mask])
        abs_y = np.abs(y[mask])
        return True, float(np.min(abs_x)), float(np.min(abs_y))
    
    def convert_safety_zone(self, msg: LaserScan):
        """Vectorized: chuyển laser ranges → xy coordinates bằng NumPy."""
        if not self.laser_scan_data:
            self.xy_coordinates = np.empty((0, 2), dtype=np.float64)
            return

        ranges = np.array(self.laser_scan_data, dtype=np.float64)
        n = len(ranges)

        # Tạo mảng góc vectorized
        angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment

        # Lọc giá trị hợp lệ (bỏ NaN, Inf)
        valid = np.isfinite(ranges)
        ranges_v = ranges[valid]
        angles_v = angles[valid]

        # Tính xy vectorized
        x = ranges_v * np.cos(angles_v)
        y = ranges_v * np.sin(angles_v)
        self.xy_coordinates = np.column_stack((x, y)) if len(x) > 0 else np.empty((0, 2), dtype=np.float64)
    
    def calculate_speed(self, min_range: float, distance_stop: float,
                       distance_slow_2: float, v_max: float) -> float:
        """GIỐNG HỆT ROS1 - tính giới hạn tốc độ"""
        limit_speed = 0.0
        
        if 0.0 <= min_range < distance_stop:
            limit_speed = 0.0
        elif distance_stop <= min_range < distance_slow_2:
            limit_speed = ((min_range - distance_stop) / (distance_slow_2 - distance_stop)) * v_max
        else:
            limit_speed = v_max
        
        if 0.0 < limit_speed < 0.05:
            limit_speed = 0.05
        
        return limit_speed
    
    def laser_scan_callback(self, msg: LaserScan):
        """GIỐNG ROS1 - xử lý laser scan và tính safety limits"""
        self.laser_scan_data = list(msg.ranges)
        self.convert_safety_zone(msg)
        
        # Tính giới hạn cho mỗi hướng (GIỐNG ROS1)
        limit_forward = self.is_point_inside_rectangle(self.rectangle_stop_forward, self.xy_coordinates)
        limit_backward = self.is_point_inside_rectangle(self.rectangle_stop_backward, self.xy_coordinates)
        limit_left = self.is_point_inside_rectangle(self.rectangle_stop_left, self.xy_coordinates)
        limit_right = self.is_point_inside_rectangle(self.rectangle_stop_right, self.xy_coordinates)
        
        # Tính sensor distances — GIỐNG HỆT ROS1 (no temporal filter)
        self.safety_msg.sensor_front = float(max(0.0, limit_forward[1]  - ROBOT_LENGTH/2))
        self.safety_msg.sensor_back  = float(max(0.0, limit_backward[1] - ROBOT_LENGTH/2))
        self.safety_msg.sensor_left  = float(max(0.0, limit_right[2]    - ROBOT_WIDTH/2))
        self.safety_msg.sensor_right = float(max(0.0, limit_left[2]     - ROBOT_WIDTH/2))
        
        # Tính speed limits (GIỐNG ROS1)
        self.safety_msg.limit_forward_speed = self.calculate_speed(
            limit_forward[1],
            DISTANCE_STOP_FORWARD + ROBOT_LENGTH/2,
            DISTANCE_LIMIT_FORWARD + ROBOT_LENGTH/2,
            V_MAX
        )
        self.safety_msg.limit_backward_speed = self.calculate_speed(
            limit_backward[1],
            DISTANCE_STOP_BACKWARD + ROBOT_LENGTH/2,
            DISTANCE_LIMIT_BACKWARD + ROBOT_LENGTH/2,
            V_MAX
        )
        self.safety_msg.limit_spin_left_speed = self.calculate_speed(
            limit_left[2],
            DISTANCE_STOP_LEFT + ROBOT_WIDTH/2,
            DISTANCE_LIMIT_LEFT + ROBOT_WIDTH/2,
            W_MAX
        )
        self.safety_msg.limit_spin_right_speed = self.calculate_speed(
            limit_right[2],
            DISTANCE_STOP_RIGHT + ROBOT_WIDTH/2,
            DISTANCE_LIMIT_RIGHT + ROBOT_WIDTH/2,
            W_MAX
        )
        
        # Publish safety message (GIỐNG ROS1)
        self.pub_safety.publish(self.safety_msg)
    
    # === SONAR CALLBACKS (GIỐNG ROS1) ===
    def cb_status_front_upL(self, msg: Range):
        self.laser_scan_sonar_front_upL_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_front_upR(self, msg: Range):
        self.laser_scan_sonar_front_upR_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_front_downL(self, msg: Range):
        self.laser_scan_sonar_front_downL_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_front_downR(self, msg: Range):
        self.laser_scan_sonar_front_downR_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_front_down(self, msg: Range):
        self.laser_scan_sonar_front_down_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_back(self, msg: Range):
        self.laser_scan_sonar_back_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_left(self, msg: Range):
        self.laser_scan_sonar_left_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def cb_status_right(self, msg: Range):
        self.laser_scan_sonar_right_msg = self._convert_range_to_laserscan(
            msg.range, msg.field_of_view, msg.header.frame_id)
    
    def _convert_range_to_laserscan(self, sonar_range: float, sonar_fov: float, frame_id: str) -> LaserScan:
        """GIỐNG ROS1 - convert Range to LaserScan"""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id
        
        angle_min = -sonar_fov / 2.0
        angle_max = sonar_fov / 2.0
        angle_increment = 0.01
        
        num_points = int((angle_max - angle_min) / angle_increment)
        num_points = min(num_points, 1000)
        ranges = [sonar_range] * num_points
        
        laser_scan_msg = LaserScan()
        laser_scan_msg.header = header
        laser_scan_msg.angle_min = angle_min
        laser_scan_msg.angle_max = angle_max
        laser_scan_msg.angle_increment = angle_increment
        laser_scan_msg.time_increment = 0.0
        laser_scan_msg.scan_time = 0.1
        laser_scan_msg.range_min = 0.0
        laser_scan_msg.range_max = 5.0
        laser_scan_msg.ranges = ranges
        
        return laser_scan_msg
    
    def _laserscan_msg(self, frame_id: str) -> LaserScan:
        """GIỐNG ROS1 - tạo template LaserScan"""
        sonar_fov = 0.25
        sonar_range = 5.0
        angle_increment = 0.01
        
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id
        
        angle_min = -sonar_fov / 2.0
        angle_max = sonar_fov / 2.0
        
        num_points = int((angle_max - angle_min) / angle_increment)
        num_points = min(num_points, 1000)
        ranges = [sonar_range] * num_points
        
        laser_scan_msg = LaserScan()
        laser_scan_msg.header = header
        laser_scan_msg.angle_min = angle_min
        laser_scan_msg.angle_max = angle_max
        laser_scan_msg.angle_increment = angle_increment
        laser_scan_msg.time_increment = 0.0
        laser_scan_msg.scan_time = 0.1
        laser_scan_msg.range_min = 0.0
        laser_scan_msg.range_max = 10.0
        laser_scan_msg.ranges = ranges
        
        return laser_scan_msg
    
    def spin_callback(self):
        """GIỐNG ROS1 - publish sonar LaserScan ở 20Hz"""
        now = self.get_clock().now().to_msg()
        
        self.laser_scan_sonar_front_upL_msg.header.stamp = now
        self.laser_scan_sonar_front_upR_msg.header.stamp = now
        self.laser_scan_sonar_front_downL_msg.header.stamp = now
        self.laser_scan_sonar_front_downR_msg.header.stamp = now
        self.laser_scan_sonar_front_down_msg.header.stamp = now
        self.laser_scan_sonar_left_msg.header.stamp = now
        self.laser_scan_sonar_right_msg.header.stamp = now
        self.laser_scan_sonar_back_msg.header.stamp = now
        
        self.laser_scan_front_upL_pub.publish(self.laser_scan_sonar_front_upL_msg)
        self.laser_scan_front_upR_pub.publish(self.laser_scan_sonar_front_upR_msg)
        self.laser_scan_front_downL_pub.publish(self.laser_scan_sonar_front_downL_msg)
        self.laser_scan_front_downR_pub.publish(self.laser_scan_sonar_front_downR_msg)
        self.laser_scan_front_down_pub.publish(self.laser_scan_sonar_front_down_msg)
        self.laser_scan_left_pub.publish(self.laser_scan_sonar_left_msg)
        self.laser_scan_right_pub.publish(self.laser_scan_sonar_right_msg)
        self.laser_scan_back_pub.publish(self.laser_scan_sonar_back_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyBulldog01Node()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
