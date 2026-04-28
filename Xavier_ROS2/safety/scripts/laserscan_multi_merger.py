#!/usr/bin/env python3
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
Laser Scan Multi Merger Node for Bulldog01 ROS2 - OPTIMIZED VERSION

Merges multiple laser scan topics into a single combined scan.
This replaces ira_laser_tools from ROS1.

Optimizations:
- NumPy vectorized operations (10-20x faster than Python loops)
- Event-driven merge (only when all scans arrive, like ROS1 C++)
- Cached TF transforms
- Pre-computed angle arrays

Subscribes to (configurable):
- /scan/lidar2d/up
- /laser_scan/back
- /laser_scan/sonar_left
- /laser_scan/sonar_right
- /laser_scan/front_sonar_down

Publishes:
- /scan_multi (merged laser scan)
- /merged_cloud (point cloud, optional)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np
import tf2_ros
from tf2_ros import TransformException
from std_msgs.msg import Header
from typing import Dict, Optional, Tuple


class LaserScanMultiMergerNode(Node):
    """ROS2 node that merges multiple laser scans - OPTIMIZED."""
    
    def __init__(self):
        super().__init__('laserscan_multi_merger')
        
        # Declare parameters
        self.declare_parameter('destination_frame', 'base_link')
        self.declare_parameter('scan_destination_topic', '/scan_multi')
        self.declare_parameter('cloud_destination_topic', '/merged_cloud')
        self.declare_parameter('merge_rate', 15.0)  # Hz - reduced from 30Hz
        self.declare_parameter('laserscan_topics', 
            '/scan/lidar2d/up /laser_scan/back /laser_scan/sonar_left /laser_scan/sonar_right /laser_scan/front_sonar_down')
        self.declare_parameter('angle_min', -3.14159)
        self.declare_parameter('angle_max', 3.14159)
        self.declare_parameter('angle_increment', 0.0175)
        self.declare_parameter('scan_time', 0.0333)
        self.declare_parameter('range_min', 0.30)
        self.declare_parameter('range_max', 10.0)

        # Robot body box filter (equivalent to ROS1 laser_filters/LaserScanBoxFilter)
        # ROS1 box_filter.yaml uses box_frame=base_laser with params:
        #   x:[-0.4,0.4], y:[-0.35,0.4]  (in base_laser sensor frame)
        #
        # TF: base_link → base_laser: translation x=0.355m, yaw=+90deg (1.57 rad)
        # Transform base_laser → base_link:
        #   x_link = -y_laser + 0.355
        #   y_link =  x_laser
        #
        # Correct box in base_link frame:
        #   y_link = x_laser ∈ [-0.4, 0.4]
        #   x_link = -y_laser + 0.355, y_laser ∈ [-0.35, 0.4]
        #         → x_link ∈ [-0.045, 0.705]
        self.declare_parameter('filter_robot_body', True)
        self.declare_parameter('robot_body_x_min', -0.05)   # = -0.35 + 0.355 (front bumper toward sensor)
        self.declare_parameter('robot_body_x_max', 0.71)    # =  0.40 + 0.355 (behind sensor in base_link)
        self.declare_parameter('robot_body_y_min', -0.4)    # = x_laser min in base_laser
        self.declare_parameter('robot_body_y_max', 0.4)     # = x_laser max in base_laser
        
        # Get parameters
        self.destination_frame = self.get_parameter('destination_frame').get_parameter_value().string_value
        scan_topic = self.get_parameter('scan_destination_topic').get_parameter_value().string_value
        cloud_topic = self.get_parameter('cloud_destination_topic').get_parameter_value().string_value
        laserscan_topics_str = self.get_parameter('laserscan_topics').get_parameter_value().string_value
        
        self.angle_min = self.get_parameter('angle_min').get_parameter_value().double_value
        self.angle_max = self.get_parameter('angle_max').get_parameter_value().double_value
        self.angle_increment = self.get_parameter('angle_increment').get_parameter_value().double_value
        self.scan_time = self.get_parameter('scan_time').get_parameter_value().double_value
        self.range_min = self.get_parameter('range_min').get_parameter_value().double_value
        self.range_max = self.get_parameter('range_max').get_parameter_value().double_value

        self.filter_robot_body = self.get_parameter('filter_robot_body').get_parameter_value().bool_value
        self.robot_body_x_min = self.get_parameter('robot_body_x_min').get_parameter_value().double_value
        self.robot_body_x_max = self.get_parameter('robot_body_x_max').get_parameter_value().double_value
        self.robot_body_y_min = self.get_parameter('robot_body_y_min').get_parameter_value().double_value
        self.robot_body_y_max = self.get_parameter('robot_body_y_max').get_parameter_value().double_value
        
        # Parse laser scan topics
        self.laserscan_topics = laserscan_topics_str.split()
        
        # TF2 buffer and listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # TF transform cache - avoid repeated lookups
        self._tf_cache: Dict[str, Tuple[float, float, float, float]] = {}  # frame -> (tx, ty, cos_yaw, sin_yaw)
        self._tf_cache_time = 0.0
        self._tf_cache_duration = 0.5  # Refresh TF cache every 0.5s
        
        # Store latest scan data from each topic
        self.scans: Dict[str, Optional[LaserScan]] = {}
        self.scans_modified: Dict[str, bool] = {}  # Track which scans have new data
        for topic in self.laserscan_topics:
            self.scans[topic] = None
            self.scans_modified[topic] = False
        
        # Subscribers for each laser scan topic
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscribers = []
        for topic in self.laserscan_topics:
            sub = self.create_subscription(
                LaserScan,
                topic,
                lambda msg, t=topic: self.scan_callback(msg, t),
                qos
            )
            self.subscribers.append(sub)
            self.get_logger().info(f'Subscribed to: {topic}')
        
        # Publishers
        self.scan_pub = self.create_publisher(LaserScan, scan_topic, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, cloud_topic, 10)
        
        # EVENT-DRIVEN like ROS1: No timer needed!
        # ROS1 merges in callback when all scans arrive
        # But we add a fallback timer in case some topics stop publishing
        merge_rate = self.get_parameter('merge_rate').get_parameter_value().double_value
        self._fallback_timer = self.create_timer(1.0 / merge_rate, self._fallback_merge)
        self._last_publish_time = 0.0
        self._min_publish_interval = 1.0 / merge_rate  # Minimum time between publishes
        
        # Pre-compute output angle array for vectorized conversion
        self.num_ranges = int((self.angle_max - self.angle_min) / self.angle_increment)
        
        self.get_logger().info(
            f'Laser Multi Merger initialized: '
            f'{len(self.laserscan_topics)} input topics -> {scan_topic}'
        )
        if self.filter_robot_body:
            self.get_logger().info(
                f'Robot body box filter ENABLED: '
                f'x:[{self.robot_body_x_min},{self.robot_body_x_max}], '
                f'y:[{self.robot_body_y_min},{self.robot_body_y_max}]'
            )
    
    def scan_callback(self, msg: LaserScan, topic: str):
        """Store incoming laser scan and mark as modified.
        
        EVENT-DRIVEN like ROS1: Check if all scans have arrived and merge immediately.
        This is more efficient than timer-based polling.
        """
        self.scans[topic] = msg
        self.scans_modified[topic] = True
        
        # Check if all scans have arrived (event-driven like ROS1)
        all_modified = all(self.scans_modified.values())
        if all_modified:
            self._try_merge()
    
    def _fallback_merge(self):
        """Fallback timer in case some topics stop publishing.
        
        Only merges if at least one scan has been modified since last publish
        and minimum interval has passed.
        """
        if any(self.scans_modified.values()):
            self._try_merge()
    
    def _try_merge(self):
        """Try to merge scans if enough time has passed since last publish."""
        current_time = self.get_clock().now().nanoseconds / 1e9
        if current_time - self._last_publish_time < self._min_publish_interval:
            return  # Too soon, skip
        
        self._last_publish_time = current_time
        self._do_merge()
        
        # Reset all modified flags after merge (like ROS1)
        for topic in self.scans_modified:
            self.scans_modified[topic] = False
    
    def _update_tf_cache(self):
        """Update cached TF transforms - called periodically, not every frame."""
        current_time = self.get_clock().now().nanoseconds / 1e9
        if current_time - self._tf_cache_time < self._tf_cache_duration:
            return  # Cache still valid
        
        self._tf_cache_time = current_time
        
        for topic, scan in self.scans.items():
            if scan is None:
                continue
            frame_id = scan.header.frame_id
            if frame_id in self._tf_cache:
                continue  # Already cached
            
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.destination_frame,
                    frame_id,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.05)
                )
                tx = transform.transform.translation.x
                ty = transform.transform.translation.y
                q = transform.transform.rotation
                yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self._tf_cache[frame_id] = (tx, ty, np.cos(yaw), np.sin(yaw))
            except TransformException as ex:
                self.get_logger().warn(f'[merger] TF failed for frame "{frame_id}": {ex}')
    
    def transform_scan_to_base_vectorized(self, scan: LaserScan) -> Optional[np.ndarray]:
        """Transform laser scan points to base_link frame using NumPy vectorization.
        
        Returns:
            np.ndarray of shape (N, 2) with [x, y] points in base_link frame,
            or None if transform not available.
        """
        if scan is None:
            return None
        
        frame_id = scan.header.frame_id
        if frame_id not in self._tf_cache:
            return None
        
        tx, ty, cos_yaw, sin_yaw = self._tf_cache[frame_id]
        
        # Convert ranges to numpy array
        ranges = np.array(scan.ranges, dtype=np.float32)
        
        # Create angle array
        angles = np.arange(len(ranges), dtype=np.float32) * scan.angle_increment + scan.angle_min
        
        # Filter valid ranges
        valid_mask = (
            np.isfinite(ranges) &
            (ranges >= scan.range_min) &
            (ranges <= scan.range_max)
        )
        
        if not np.any(valid_mask):
            return None
        
        ranges_valid = ranges[valid_mask]
        angles_valid = angles[valid_mask]
        
        # Calculate positions in scan frame (vectorized)
        x_scan = ranges_valid * np.cos(angles_valid)
        y_scan = ranges_valid * np.sin(angles_valid)
        
        # Transform to base_link frame (vectorized rotation + translation)
        x_base = x_scan * cos_yaw - y_scan * sin_yaw + tx
        y_base = x_scan * sin_yaw + y_scan * cos_yaw + ty
        
        return np.column_stack((x_base, y_base))
    
    def _do_merge(self):
        """Merge all scans and publish - OPTIMIZED with NumPy vectorization."""
        # Update TF cache periodically
        self._update_tf_cache()
        
        # Collect points from all scans using vectorized transform
        all_points_list = []
        for topic, scan in self.scans.items():
            if scan is not None:
                points = self.transform_scan_to_base_vectorized(scan)
                if points is not None and len(points) > 0:
                    all_points_list.append(points)
        
        if not all_points_list:
            return  # No valid scans
        
        # Concatenate all points
        all_points = np.vstack(all_points_list)
        
        # Apply robot body box filter using vectorized boolean masking
        if self.filter_robot_body:
            mask = ~(
                (all_points[:, 0] >= self.robot_body_x_min) &
                (all_points[:, 0] <= self.robot_body_x_max) &
                (all_points[:, 1] >= self.robot_body_y_min) &
                (all_points[:, 1] <= self.robot_body_y_max)
            )
            all_points = all_points[mask]
        
        if len(all_points) == 0:
            return
        
        # Convert points back to ranges using vectorized operations
        x = all_points[:, 0]
        y = all_points[:, 1]
        distances = np.sqrt(x*x + y*y)
        angles = np.arctan2(y, x)
        
        # Filter by range
        valid_mask = (distances >= self.range_min) & (distances <= self.range_max)
        valid_mask &= (angles >= self.angle_min) & (angles <= self.angle_max)
        
        distances = distances[valid_mask]
        angles = angles[valid_mask]
        
        # Initialize ranges with inf
        ranges = np.full(self.num_ranges, np.inf, dtype=np.float32)
        
        # Calculate indices and update ranges (keep minimum at each angle)
        if len(distances) > 0:
            indices = ((angles - self.angle_min) / self.angle_increment).astype(np.int32)
            valid_idx = (indices >= 0) & (indices < self.num_ranges)
            indices = indices[valid_idx]
            distances = distances[valid_idx]
            
            # Use np.minimum.at for efficient scatter-reduce
            np.minimum.at(ranges, indices, distances)
        
        # Replace inf with nan for output
        ranges[np.isinf(ranges)] = np.nan
        
        # Create and publish merged scan
        merged_scan = LaserScan()
        merged_scan.header.stamp = self.get_clock().now().to_msg()
        merged_scan.header.frame_id = self.destination_frame
        merged_scan.angle_min = self.angle_min
        merged_scan.angle_max = self.angle_max
        merged_scan.angle_increment = self.angle_increment
        merged_scan.time_increment = 0.0
        merged_scan.scan_time = self.scan_time
        merged_scan.range_min = self.range_min
        merged_scan.range_max = self.range_max
        merged_scan.ranges = ranges.tolist()  # ROS2 requires list for ranges field
        
        self.scan_pub.publish(merged_scan)
        
        # Optionally publish as point cloud (only if subscribers exist)
        if self.cloud_pub.get_subscription_count() > 0:
            self._publish_cloud_vectorized(all_points)
    
    def _publish_cloud_vectorized(self, points: np.ndarray):
        """Publish points as PointCloud2 using vectorized conversion."""
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.destination_frame
        
        # Add z=0 column
        z = np.zeros((len(points), 1), dtype=np.float32)
        cloud_points = np.hstack((points.astype(np.float32), z))
        
        cloud_msg = point_cloud2.create_cloud_xyz32(header, cloud_points.tolist())
        self.cloud_pub.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaserScanMultiMergerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
