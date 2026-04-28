#!/usr/bin/env python3
"""
GPS Fix Force Node - ROS2
Fake GPS coordinates for indoor testing.

Port from ROS1: gps_fix_force.py

Usage (standalone):
  python3 gps_fix_force.py

Usage (in container):
  docker exec -it bulldog01_ros2 bash
  cd /bulldog01_ros2_ws
  source install/setup.bash
  python3 src/ublox_gps/scripts/gps_fix_force.py
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus

# 📍 TỌA ĐỘ CỐ ĐỊNH - Thay đổi theo vị trí mong muốn
FIX_LAT = 20.959767
FIX_LON = 105.746454
FIX_ALT = 0.0


class GpsFixForce(Node):
    def __init__(self):
        super().__init__('gps_fix_ekf_force')
        
        # Publisher trước để tránh race condition
        self.pub = self.create_publisher(NavSatFix, '/ekf/gps/filtered', 10)
        
        # Subscriber
        self.sub = self.create_subscription(
            NavSatFix,
            '/ekf/gps/filtered',  # Subscribe từ topic raw (renamed từ driver)
            self.callback,
            10
        )
        
        # Timer để publish liên tục ngay cả khi không có input
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10Hz
        
        self.last_header = None
        
        self.get_logger().info(f'GPS Fix Force Node started')
        self.get_logger().info(f'Fixed coordinates: lat={FIX_LAT}, lon={FIX_LON}, alt={FIX_ALT}')

    def callback(self, data: NavSatFix):
        """Callback khi nhận GPS data từ driver"""
        self.last_header = data.header
        self.publish_fixed_gps()

    def timer_callback(self):
        """Timer callback để publish liên tục"""
        self.publish_fixed_gps()

    def publish_fixed_gps(self):
        """Publish GPS message với tọa độ cố định"""
        msg = NavSatFix()
        
        # Giữ thời gian để hệ thống không lỗi TF / EKF
        if self.last_header is not None:
            msg.header = self.last_header
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gps"
        
        # GPS luôn hợp lệ - RTK Fixed = 4 (GGA quality, matching ublox driver)
        msg.status.status = 4  # RTK Fixed (ublox-extended value)
        msg.status.service = NavSatStatus.SERVICE_GPS
        
        # 📍 TỌA ĐỘ CỐ ĐỊNH
        msg.latitude = FIX_LAT
        msg.longitude = FIX_LON
        msg.altitude = FIX_ALT
        
        # 📉 Covariance nhỏ để EKF tin GPS
        msg.position_covariance = [
            0.0001, 0.0,    0.0,
            0.0,    0.0001, 0.0,
            0.0,    0.0,    0.0001
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsFixForce()
    
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except:
            pass
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
