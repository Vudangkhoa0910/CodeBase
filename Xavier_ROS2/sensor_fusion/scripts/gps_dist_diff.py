#!/usr/bin/env python3
"""
gps_dist_diff.py – ROS 2 Humble port
Calculates distance between original and filtered GPS
Ported from ROS1: bulldog01/catkin_ws/src/dev/sensor_fusion/scripts/gps_dist_diff.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import math


def haversine(lat1, lon1, lat2, lon2):
    """Calculate the great circle distance between two points on earth (in meters)"""
    R = 6371000  # Earth's radius in meters
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = math.sin(delta_phi / 2)**2 + \
        math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return R * c


class GPSDistanceDiff(Node):
    def __init__(self):
        super().__init__('gps_distance_diff')
        
        self.original_gps = None
        self.filtered_gps = None
        self.start_gps = None  # Store starting point from original GPS

        self.sub_original = self.create_subscription(
            NavSatFix, "/ublox/fix", self.original_callback, 10)
        self.sub_filtered = self.create_subscription(
            NavSatFix, "/ekf/gps/filtered", self.filtered_callback, 10)
        
        self.get_logger().info("GPS Distance Diff node initialized")

    def original_callback(self, msg):
        self.original_gps = msg
        if self.start_gps is None and msg.status.status >= 0:  # Valid fix
            self.start_gps = msg  # Set starting point from original GPS
        self.calculate_distances()

    def filtered_callback(self, msg):
        self.filtered_gps = msg
        self.calculate_distances()

    def calculate_distances(self):
        if self.original_gps is None or self.filtered_gps is None:
            return

        # Calculate distance between original and filtered GPS
        lat1 = self.original_gps.latitude
        lon1 = self.original_gps.longitude
        lat2 = self.filtered_gps.latitude
        lon2 = self.filtered_gps.longitude
        orig_filt_distance = haversine(lat1, lon1, lat2, lon2)

        # Calculate distance from current filtered GPS to starting point
        if self.start_gps is not None:
            start_lat = self.start_gps.latitude
            start_lon = self.start_gps.longitude
            curr_lat = self.filtered_gps.latitude
            curr_lon = self.filtered_gps.longitude
            start_curr_distance = haversine(start_lat, start_lon, curr_lat, curr_lon)
            self.get_logger().info(
                f"Distance from current point to start point: {start_curr_distance:.2f} meters "
                f"with the error is: {orig_filt_distance:.2f} meters"
            )


def main(args=None):
    rclpy.init(args=args)
    node = GPSDistanceDiff()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
