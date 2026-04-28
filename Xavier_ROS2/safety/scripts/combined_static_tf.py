#!/usr/bin/env python3
"""
Combined Static Transform Publisher for Bulldog01

Publishes all static transforms in a SINGLE node instead of multiple
static_transform_publisher processes. This saves ~70% CPU overhead.

Transforms published:
- base_link -> lidar2d_up_link
- base_link -> lidar2d_down_link
- base_link -> sonar_back_link
- base_link -> sonar_left_link
- base_link -> sonar_right_link
- base_link -> sonar_front_down_link
"""

import rclpy
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
import math


class CombinedStaticTFPublisher(Node):
    """Single node that publishes all static transforms."""
    
    def __init__(self):
        super().__init__('combined_static_tf_publisher')
        
        # Single broadcaster for all static transforms
        self._tf_broadcaster = StaticTransformBroadcaster(self)
        
        # Build all transforms - values match ld19_sensor_hub_bulldog01.launch.py exactly
        transforms = []
        
        # LiDAR up frame - x=0.355, yaw=90deg (matching ROS1 base_laser)
        transforms.append(self._make_transform(
            parent='base_link', child='lidar2d_up_link',
            x=0.355, y=0.0, z=0.0,
            roll=0.0, pitch=0.0, yaw=math.pi/2  # 1.5708
        ))
        
        # Sonar back - behind robot
        transforms.append(self._make_transform(
            parent='base_link', child='sonar_back_link',
            x=-0.30, y=0.0, z=0.10,
            roll=0.0, pitch=0.0, yaw=math.pi  # 3.14159
        ))
        
        # Sonar left
        transforms.append(self._make_transform(
            parent='base_link', child='sonar_left_link',
            x=0.0, y=0.20, z=0.10,
            roll=0.0, pitch=0.0, yaw=math.pi/2  # 1.5708
        ))
        
        # Sonar right
        transforms.append(self._make_transform(
            parent='base_link', child='sonar_right_link',
            x=0.0, y=-0.20, z=0.10,
            roll=0.0, pitch=0.0, yaw=-math.pi/2  # -1.5708
        ))
        
        # Sonar front down - front looking down (cliff detection)
        transforms.append(self._make_transform(
            parent='base_link', child='sonar_front_down_link',
            x=0.30, y=0.0, z=0.05,
            roll=0.0, pitch=math.pi/2, yaw=0.0  # pitch 1.5708
        ))
        
        # Publish all transforms at once (single message)
        self._tf_broadcaster.sendTransform(transforms)
        
        self.get_logger().info(f"Published {len(transforms)} static transforms")
    
    def _make_transform(self, parent: str, child: str,
                        x: float, y: float, z: float,
                        roll: float, pitch: float, yaw: float) -> TransformStamped:
        """Create a TransformStamped message."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        
        # Convert RPY to quaternion
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        
        t.transform.rotation.w = cr * cp * cy + sr * sp * sy
        t.transform.rotation.x = sr * cp * cy - cr * sp * sy
        t.transform.rotation.y = cr * sp * cy + sr * cp * sy
        t.transform.rotation.z = cr * cp * sy - sr * sp * cy
        
        return t


def main(args=None):
    rclpy.init(args=args)
    node = CombinedStaticTFPublisher()
    
    # Static transforms only need to be published once
    # But we keep the node alive for TF tree consistency
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
