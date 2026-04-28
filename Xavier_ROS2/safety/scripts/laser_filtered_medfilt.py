#!/usr/bin/env python3
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
Laser Scan Median Filter Node for Bulldog01 ROS2

Applies simple median filter to merged laser scan data to reduce noise.
Ported from bulldog01 ROS1 implementation - kept simple.

Subscribes: /scan_multi (merged laser scan from multiple sources)
Publishes: /filtered/laser_scan/topic (filtered laser scan)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np
from scipy.signal import medfilt


class LaserScanMedianFilterNode(Node):
    """ROS2 node that applies simple median filter to laser scan data."""
    
    def __init__(self):
        super().__init__('laser_scan_median_filter_node')
        
        # Declare parameters
        self.declare_parameter('input_topic', '/scan_multi')
        self.declare_parameter('output_topic', '/filtered/laser_scan/topic')
        self.declare_parameter('kernel_size', 5)  # Standard kernel size
        
        # Get parameters
        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        output_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        self.kernel_size = self.get_parameter('kernel_size').get_parameter_value().integer_value
        
        # Ensure kernel size is odd
        if self.kernel_size % 2 == 0:
            self.kernel_size += 1
            self.get_logger().warn(f'Kernel size must be odd, adjusted to {self.kernel_size}')
        
        # Subscriber and Publisher
        self.scan_sub = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            1
        )
        
        self.scan_pub = self.create_publisher(LaserScan, output_topic, 10)
        
        self.get_logger().info(
            f'Laser Scan Median Filter initialized: {input_topic} -> {output_topic} '
            f'(kernel_size={self.kernel_size})'
        )
    
    def scan_callback(self, scan_msg: LaserScan):
        """Apply median filter to laser scan ranges — vectorized (giống ROS1).

        Dùng scipy.signal.medfilt (C compiled, vectorized) thay vì
        Python for-loop. Đây là cách ROS1 làm: 1 lệnh gọi duy nhất,
        nhanh gấp 50-100x so với vòng lặp Python.

        NaN handling: thay NaN→range_max trước medfilt, restore NaN sau.
        Với kernel=5, cần ≥3 giá trị range_max liên tiếp mới che obstacle
        → an toàn cho các cạnh vật thể.
        """
        ranges = np.array(scan_msg.ranges, dtype=np.float64)

        # Vectorized NaN-safe median filter (giống ROS1 scipy approach)
        nan_mask = ~np.isfinite(ranges)
        ranges[nan_mask] = scan_msg.range_max  # tạm thay NaN
        ranges_filtered = medfilt(ranges, kernel_size=self.kernel_size)
        ranges_filtered[nan_mask] = float('nan')  # restore NaN gốc
        
        # Create filtered message
        filtered_msg = LaserScan()
        filtered_msg.header = scan_msg.header
        filtered_msg.angle_min = scan_msg.angle_min
        filtered_msg.angle_max = scan_msg.angle_max
        filtered_msg.angle_increment = scan_msg.angle_increment
        filtered_msg.time_increment = scan_msg.time_increment
        filtered_msg.scan_time = scan_msg.scan_time
        filtered_msg.range_min = scan_msg.range_min
        filtered_msg.range_max = scan_msg.range_max
        filtered_msg.ranges = ranges_filtered.tolist()
        filtered_msg.intensities = list(scan_msg.intensities) if scan_msg.intensities else []
        
        # Publish filtered scan
        self.scan_pub.publish(filtered_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaserScanMedianFilterNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
