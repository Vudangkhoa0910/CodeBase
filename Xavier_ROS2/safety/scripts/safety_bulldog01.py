#!/usr/bin/env python3
"""
Safety Node for Bulldog01 ROS2

Converted from bulldog01 ROS1 safety.py implementation.
This node computes safety speed limits based on:
- Merged laser scan data from /filtered/laser_scan/topic
- Sonar data from /sonar/* topics
- Robot odometry

Output: /safety_limit_speed (cargobot_msgs/Safety)

Key differences from bulldog05:
- Uses ROS topics for sonar data (not CAN bus)
- Uses merged/filtered laser scan (not individual LiDARs)
- Outputs safety limits (not direct cmd_vel)
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from sensor_msgs.msg import Range, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from cargobot_msgs.msg import Safety


# Robot dimensions
ROBOT_WIDTH = 0.6   # meters
ROBOT_LENGTH = 0.8  # meters

# Speed limits
V_MAX = 4.1  # m/s (forward)
W_MAX = 1.0  # rad/s (angular)

# Safety distances
DISTANCE_STOP_FORWARD = 0.2
DISTANCE_STOP_BACKWARD = 0.2
DISTANCE_STOP_LEFT = 0.2
DISTANCE_STOP_RIGHT = 0.2

DISTANCE_LIMIT_FORWARD = 4.0
DISTANCE_LIMIT_BACKWARD = 4.0
DISTANCE_LIMIT_LEFT = 2.0
DISTANCE_LIMIT_RIGHT = 2.0

# Deceleration
DECELERATION_ACCEL = 1.0  # m/s^2
TIME_REACTION = 0.1  # seconds


class Rectangle:
    """Defines a rectangular safety zone around the robot."""
    def __init__(self, x_min, y_min, x_max, y_max):
        self.x_min = x_min
        self.y_min = y_min
        self.x_max = x_max
        self.y_max = y_max


class SafetyNode(Node):
    """
    Safety node that computes speed limits based on sensor data.
    
    Subscribes to:
    - /filtered/laser_scan/topic (merged and filtered laser scan)
    - /sonar/* (individual sonar sensors)
    - /odom (robot odometry)
    
    Publishes:
    - /safety_limit_speed (cargobot_msgs/Safety)
    - /laser_scan/* (sonar data converted to LaserScan format for visualization)
    """
    
    def __init__(self):
        super().__init__('safety_node')
        
        # Safety zones
        self.rectangle_stop_forward = Rectangle(
            y_min=-ROBOT_WIDTH/2 - DISTANCE_STOP_LEFT,
            x_min=ROBOT_LENGTH/2 - 0.2,
            y_max=ROBOT_WIDTH/2 + DISTANCE_STOP_RIGHT,
            x_max=ROBOT_LENGTH/2 + float("inf")
        )
        self.rectangle_stop_backward = Rectangle(
            y_min=-ROBOT_WIDTH/2 - 0.2,
            x_min=-(ROBOT_LENGTH/2 + float("inf")),
            y_max=ROBOT_WIDTH/2 + DISTANCE_STOP_RIGHT,
            x_max=-ROBOT_LENGTH/2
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
        
        # State variables
        self.xy_coordinates = []
        self.laser_scan_data = []
        self.odom_msg = Odometry()
        self.safety_msg = Safety()
        
        # Sonar data storage
        self.sonar_data = {
            'front_upL': 4.5,
            'front_upR': 4.5,
            'front_downL': 4.5,
            'front_downR': 4.5,
            'front_down': 4.5,
            'back': 4.5,
            'left': 4.5,
            'right': 4.5
        }
        
        # Sonar LaserScan messages for visualization
        self.sonar_laserscan_msgs = {}
        for name in self.sonar_data.keys():
            self.sonar_laserscan_msgs[name] = self._create_laserscan_msg(f"sonar_{name}_link")
        
        # Subscribers - Laser scan
        self.laser_scan_sub = self.create_subscription(
            LaserScan,
            '/filtered/laser_scan/topic',
            self.laser_scan_callback,
            10
        )
        
        # Subscribers - Sonar sensors
        self.sonar_subs = {}
        sonar_topics = [
            ('front_upL', '/sonar/front_upL'),
            ('front_upR', '/sonar/front_upR'),
            ('front_downL', '/sonar/front_downL'),
            ('front_downR', '/sonar/front_downR'),
            ('front_down', '/sonar/front_down'),
            ('back', '/sonar/back'),
            ('left', '/sonar/left'),
            ('right', '/sonar/right'),
        ]
        for name, topic in sonar_topics:
            self.sonar_subs[name] = self.create_subscription(
                Range,
                topic,
                lambda msg, n=name: self.sonar_callback(msg, n),
                10
            )
        
        # Subscriber - Odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # Publishers
        self.safety_pub = self.create_publisher(Safety, '/safety_limit_speed', 10)
        
        # Sonar LaserScan publishers (for visualization/merging)
        self.sonar_laserscan_pubs = {}
        laserscan_topics = {
            'front_upL': '/laser_scan/front_sonar_upL',
            'front_upR': '/laser_scan/front_sonar_upR',
            'front_downL': '/laser_scan/front_sonar_downL',
            'front_downR': '/laser_scan/front_sonar_downR',
            'front_down': '/laser_scan/front_sonar_down',
            'back': '/laser_scan/back',
            'left': '/laser_scan/sonar_left',
            'right': '/laser_scan/sonar_right',
        }
        for name, topic in laserscan_topics.items():
            self.sonar_laserscan_pubs[name] = self.create_publisher(LaserScan, topic, 10)
        
        # Timer to publish sonar LaserScan messages at 20Hz
        self.timer = self.create_timer(0.05, self.publish_sonar_laserscan)
        
        self.get_logger().info('Safety Node initialized (bulldog01 architecture)')
    
    def _create_laserscan_msg(self, frame_id, sonar_fov=0.25, sonar_range=5.0):
        """Create a LaserScan message template for sonar visualization."""
        angle_increment = 0.01
        angle_min = -sonar_fov / 2.0
        angle_max = sonar_fov / 2.0
        num_points = min(int((angle_max - angle_min) / angle_increment), 1000)
        
        msg = LaserScan()
        msg.header.frame_id = frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = angle_increment
        msg.time_increment = 0.0
        msg.scan_time = 0.1
        msg.range_min = 0.0
        msg.range_max = 10.0
        msg.ranges = [sonar_range] * num_points
        
        return msg
    
    def sonar_callback(self, msg: Range, sonar_name: str):
        """Handle sonar Range message."""
        self.sonar_data[sonar_name] = msg.range
        
        # Update LaserScan message for this sonar
        if sonar_name in self.sonar_laserscan_msgs:
            num_points = len(self.sonar_laserscan_msgs[sonar_name].ranges)
            self.sonar_laserscan_msgs[sonar_name].ranges = [msg.range] * num_points
    
    def odom_callback(self, msg: Odometry):
        """Handle odometry message."""
        self.odom_msg = msg
    
    def laser_scan_callback(self, msg: LaserScan):
        """Handle merged/filtered laser scan message."""
        self.laser_scan_data = list(msg.ranges)
        self.convert_safety_zone()
        
        # Calculate safety limits
        limit_forward = self.is_point_inside_rectangle(self.rectangle_stop_forward, self.xy_coordinates)
        limit_backward = self.is_point_inside_rectangle(self.rectangle_stop_backward, self.xy_coordinates)
        limit_left = self.is_point_inside_rectangle(self.rectangle_stop_left, self.xy_coordinates)
        limit_right = self.is_point_inside_rectangle(self.rectangle_stop_right, self.xy_coordinates)
        
        # Update safety message
        self.safety_msg.sensor_right = max(0.0, limit_left[2] - ROBOT_WIDTH/2)
        self.safety_msg.sensor_front = max(0.0, limit_forward[1] - ROBOT_LENGTH/2)
        self.safety_msg.sensor_left = max(0.0, limit_right[2] - ROBOT_WIDTH/2)
        self.safety_msg.sensor_back = max(0.0, limit_backward[1] - ROBOT_LENGTH/2)
        
        # Calculate speed limits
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
        
        # Publish safety message
        self.safety_pub.publish(self.safety_msg)
    
    def convert_safety_zone(self):
        """Convert laser scan ranges to XY coordinates."""
        self.xy_coordinates = []
        
        if not self.laser_scan_data:
            return
        
        # Laser scan parameters
        laser_angle_min = math.pi
        laser_angle_increment = 0.0175  # ~1 degree
        
        for i, distance in enumerate(self.laser_scan_data):
            # Skip invalid values
            if math.isnan(distance) or math.isinf(distance):
                continue
            
            # Calculate XY coordinates
            angle = laser_angle_min + i * laser_angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            
            self.xy_coordinates.append((x, y))
    
    def is_point_inside_rectangle(self, rectangle: Rectangle, points: list):
        """
        Check if any points are inside the safety rectangle.
        
        Returns:
            (is_inside, min_range_x, min_range_y)
        """
        inside_safety_zone = False
        min_range_x = float("inf")
        min_range_y = float("inf")
        
        for point in points:
            point_x, point_y = point
            
            if (rectangle.x_min <= point_x <= rectangle.x_max and
                rectangle.y_min <= point_y <= rectangle.y_max):
                inside_safety_zone = True
                
                if abs(point_x) < min_range_x:
                    min_range_x = abs(point_x)
                
                if abs(point_y) < min_range_y:
                    min_range_y = abs(point_y)
        
        return (inside_safety_zone, min_range_x, min_range_y)
    
    def calculate_speed(self, min_range: float, distance_stop: float, 
                       distance_slow: float, v_max: float) -> float:
        """
        Calculate speed limit based on obstacle distance.
        
        Uses linear interpolation between stop and slow distances.
        """
        if 0.0 <= min_range < distance_stop:
            limit_speed = 0.0
        elif distance_stop <= min_range < distance_slow:
            limit_speed = ((min_range - distance_stop) / (distance_slow - distance_stop)) * v_max
        else:
            limit_speed = v_max
        
        # Minimum non-zero speed
        if 0.0 < limit_speed < 0.05:
            limit_speed = 0.05
        
        return limit_speed
    
    def publish_sonar_laserscan(self):
        """Publish sonar data as LaserScan messages for visualization."""
        now = self.get_clock().now().to_msg()
        
        for name, msg in self.sonar_laserscan_msgs.items():
            msg.header.stamp = now
            if name in self.sonar_laserscan_pubs:
                self.sonar_laserscan_pubs[name].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
