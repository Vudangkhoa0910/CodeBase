#!/usr/bin/env python3
"""
Steering Predictor module for ROS2 behaviour cloning.

This module implements the SteeringPredictor class, which processes
sensor data and generates control commands for autonomous driving.
"""

import math
import time
import threading
import queue
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from cv_bridge import CvBridge

# ROS2 messages
from std_msgs.msg import Float32, Int32, Header
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CompressedImage, Imu
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

# Custom messages
from cargobot_msgs_ros2.msg import DriveState, LaneFollowing
from cargobot_msgs_ros2.msg import MapStatus, MotionStatus, RobotStatus

# Local imports
from .config import config
from .image_processing import preprocess_image_bgr, normalize

# Get configuration
system_config = config["system"]
ros_topics = config["ros_topics"]
drive_control = config["drive_control"]
drive_modes = config["drive_modes"]
RESIZE_DIM = tuple(config["image_processing"].get("resize_dim", (256, 256)))


def py_clip(x, l, u):
    """Clip value x to range [l, u]."""
    return l if x < l else u if x > u else x


def euler_from_quaternion(x, y, z, w):
    """
    Convert a quaternion into euler angles (roll, pitch, yaw).
    
    Args:
        x, y, z, w: Quaternion components
        
    Returns:
        roll, pitch, yaw in radians (counterclockwise)
    """
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = np.arctan2(t0, t1)
    
    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch_y = np.arcsin(t2)
    
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = np.arctan2(t3, t4)
    
    return roll_x, pitch_y, yaw_z


class SteeringPredictor:
    """
    Steering prediction and control for autonomous navigation in ROS2.
    
    This class handles sensor data processing, model inference coordination,
    and control command generation for autonomous driving.
    """
    
    def __init__(self, node: Node, total_camera: int = 3):
        """
        Initialize the steering predictor.
        
        Args:
            node: ROS2 node instance
            total_camera: Number of cameras to use (3 or 4)
        """
        self.node = node
        self.total_camera = total_camera
        self.logger = node.get_logger()
        
        # State variables
        self.lane_follow_ready = 1
        self.drive_mode = drive_modes.get("AI", 2)
        
        # Image processing
        self.image_bridge = CvBridge()
        self.map_bridge = CvBridge()
        
        # Sensor data variables
        self.image = None
        self.routed_map = None
        self.imu = None
        self.global_path = None
        self.yaw = None
        self.roll = None
        self.pitch = None
        self.gps_error = None
        
        # Navigation state
        self.time = 0.0
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.old_time = 0.0
        self.old_seq = 0
        self.seq = 0
        self.map_time = 0.0
        self.road_type = 0
        self.road_width = 0.0
        self.high_cmd = 0
        self.front_limit_speed = 1.0
        self.rear_limit_speed = -1.0
        self.contermet = 0.0
        self.offset = system_config.get("angular_offset", 0.005)
        
        # Flags
        self.high_cmd_tele = 0
        self.high_cmd_tele_flag = False
        self.image_flag = False
        self.map_flag = False
        self.offset_flag = False
        
        # Multi-camera handling
        self.image_queue = queue.Queue()
        self.received_images = {}
        self.lock = threading.Lock()
        
        # Camera topics
        camera_topics = ros_topics.get("camera", {})
        self.topics = [
            camera_topics.get("front", "/camera_front/camera/image_raw/compressed"),
            camera_topics.get("left", "/camera_left/camera/image_raw/compressed"),
            camera_topics.get("right", "/camera_right/camera/image_raw/compressed"),
            camera_topics.get("back", "/camera_back/camera/image_raw/compressed")
        ]
        
        # Initialize image received flags
        self.image_received = {self.topics[idx]: False for idx in range(self.total_camera)}
        
        # Last commands for fallback
        self.last_lane_following = LaneFollowing()
        
        # Start image processing thread
        self.processing_thread = threading.Thread(target=self._process_images_thread, daemon=True)
        self.processing_thread.start()
    
    def preprocess(self, image):
        """
        Preprocess image for model inference.
        
        Args:
            image: Input image (BGR format)
            
        Returns:
            Preprocessed image ready for model inference
        """
        image = cv2.resize(image, RESIZE_DIM)
        # Normalize for BGR format
        image = normalize(image, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        image = np.transpose(image, [2, 0, 1])
        return image
    
    def multithread_image_callback(self, msg, topic_name: str):
        """
        Callback for multi-threaded image processing.
        
        Args:
            msg: CompressedImage message
            topic_name: Source topic name
        """
        try:
            cv_image = self.image_bridge.compressed_imgmsg_to_cv2(msg)
            preprocessed_image = self.preprocess(cv_image)
            with self.lock:
                self.image_queue.put((topic_name, preprocessed_image))
                self.image_received[topic_name] = True
        except Exception as e:
            self.logger.error(f'Error in image callback for {topic_name}: {e}')
    
    def _process_images_thread(self):
        """Background thread for processing images."""
        while rclpy.ok():
            try:
                topic_name, image = self.image_queue.get(timeout=1.0)
                with self.lock:
                    self.received_images[topic_name] = image
            except queue.Empty:
                pass
            except Exception as e:
                self.logger.error(f'Error in image processing thread: {e}')
    
    def stack_images(self):
        """
        Stack preprocessed images from all cameras.
        
        Returns:
            Stacked images array ready for model inference
        """
        with self.lock:
            preprocessed_images = [self.received_images[self.topics[idx]] 
                                   for idx in range(self.total_camera)]
        preprocessed_images = np.concatenate(preprocessed_images, axis=0)
        return np.expand_dims(preprocessed_images, axis=0).astype(np.float32)
    
    def check_all_images_received(self):
        """
        Check if all camera images have been received.
        
        Returns:
            True if all images received, False otherwise
        """
        with self.lock:
            return all(self.image_received[self.topics[idx]] 
                      for idx in range(self.total_camera))
    
    def drive_state_callback(self, data: DriveState):
        """Callback for drive state messages."""
        try:
            self.drive_mode = data.drive_mode_state
        except Exception as e:
            self.logger.error(f'Error in drive state callback: {e}')
    
    def odom_callback(self, data: Odometry):
        """Callback for odometry messages."""
        self.linear_x = data.twist.twist.linear.x
        self.angular_z = data.twist.twist.angular.z
    
    def motion_callback(self, data: MotionStatus):
        """Callback for motion status messages."""
        self.front_limit_speed = data.threshold_linear_above
        self.rear_limit_speed = data.threshold_linear_below
    
    def robot_status_callback(self, data: RobotStatus):
        """Callback for robot status messages."""
        self.contermet = data.contermet_all
    
    def robot_offset_callback(self, data: Float32):
        """Callback for robot offset messages."""
        self.offset = data.data
        self.offset_flag = True
    
    def gps_error_callback(self, data: NavSatFix):
        """Callback for GPS fix messages."""
        try:
            gps_error = (data.position_covariance[0] + data.position_covariance[4]) * 0.5
            self.gps_error = gps_error
        except Exception as e:
            self.logger.error(f'Error in GPS error callback: {e}')
    
    def compressed_image_callback(self, msg: CompressedImage):
        """Callback for single compressed image (single camera mode)."""
        try:
            self.image = self.image_bridge.compressed_imgmsg_to_cv2(msg)
            stamp = msg.header.stamp
            self.old_time = self.time
            self.time = stamp.sec + stamp.nanosec * 1e-9
            self.old_seq = self.seq
            self.seq += 1
            self.image_flag = True
        except Exception as e:
            self.logger.error(f'Error in compressed image callback: {e}')
    
    def routed_map_callback(self, msg: Image):
        """Callback for routed map messages."""
        try:
            if msg.encoding == '8UC3':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == '8UC1':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            elif msg.encoding == '8UC4':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGBA2BGR)
            elif msg.encoding == 'bgr8':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'rgb8':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGB2BGR)
            else:
                self.logger.error(f'Unsupported encoding: {msg.encoding}')
                return
            
            self.map_flag = True
            self.map_time = time.time()
        except Exception as e:
            self.logger.error(f'Error converting ROS Image to OpenCV Image: {e}')
    
    def status_callback(self, data: MapStatus):
        """Callback for map status messages."""
        try:
            self.road_type = data.service
            self.road_width = data.width_of_path
            self.high_cmd = data.high_cmd
        except Exception as e:
            self.logger.error(f'Error in status callback: {e}')
    
    def imu_callback(self, data: Imu):
        """Callback for IMU messages."""
        try:
            roll, pitch, yaw = euler_from_quaternion(
                data.orientation.x,
                data.orientation.y,
                data.orientation.z,
                data.orientation.w
            )
            self.roll = np.float32(roll)
            self.pitch = np.float32(pitch)
            self.yaw = np.float32(yaw)
        except Exception as e:
            self.logger.error(f'Error in IMU callback: {e}')
    
    @staticmethod
    def finetune(angular_velocity, linear_velocity, ratio):
        """
        Fine-tune velocity based on angular velocity magnitude.
        
        Args:
            angular_velocity: Angular velocity
            linear_velocity: Linear velocity
            ratio: Adjustment ratio
            
        Returns:
            Adjusted (linear_velocity, angular_velocity) tuple
        """
        if ratio > 1.5:
            ratio = 1.5
        if abs(angular_velocity) > 0.04 and abs(angular_velocity) <= 0.10:
            angular_velocity = angular_velocity * (ratio * 0.8)
        elif abs(angular_velocity) > 0.10 and abs(angular_velocity) <= 0.20:
            angular_velocity = angular_velocity * (ratio * 0.85)
        elif abs(angular_velocity) > 0.20 and abs(angular_velocity) <= 0.30:
            angular_velocity = angular_velocity * (ratio * 0.9)
        elif abs(angular_velocity) > 0.30 and abs(angular_velocity) <= 0.40:
            angular_velocity = angular_velocity * (ratio * 0.95)
        elif abs(angular_velocity) > 0.40:
            angular_velocity = angular_velocity * ratio

        linear_velocity = linear_velocity * ratio
        return linear_velocity, angular_velocity
