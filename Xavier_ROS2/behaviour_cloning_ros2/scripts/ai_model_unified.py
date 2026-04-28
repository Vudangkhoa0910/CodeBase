#!/usr/bin/env python3
"""
Unified AI Model Node for ROS2 - Supports multiple model types.

This node provides a unified interface for different behaviour cloning models:
- Standard (single camera with map)
- No map (single camera without map)
- Multi-camera (3 or 4 cameras)
- High command (with navigation commands)
"""

import os
import time
import cv2
import numpy as np
import onnxruntime as ort

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from cv_bridge import CvBridge

from std_msgs.msg import Float32, Int32
from sensor_msgs.msg import Image, CompressedImage, Imu
from nav_msgs.msg import Odometry

# Import custom messages
from cargobot_msgs_ros2.msg import DriveState, LaneFollowing, MapStatus, MotionStatus, RobotStatus

# Import local modules
try:
    from behaviour_cloning_ros2.config import config
    from behaviour_cloning_ros2.image_processing import normalize
    from behaviour_cloning_ros2.steering_predictor import SteeringPredictor, py_clip
except ImportError:
    from config import config
    from image_processing import normalize
    from steering_predictor import SteeringPredictor, py_clip


class UnifiedAIModelNode(Node):
    """
    Unified ROS2 Node supporting multiple AI model types.
    """
    
    MODEL_TYPES = ['standard', 'no_map', 'multi_cam', 'multi_cam_bgr', 'high_cmd']
    
    def __init__(self):
        super().__init__('unified_ai_model')
        
        # Declare parameters
        self.declare_parameter('model_type', 'standard')
        self.declare_parameter('model_path', '')
        self.declare_parameter('total_camera', 1)
        self.declare_parameter('ai_rate', 40)
        self.declare_parameter('angular_offset', 0.005)
        
        # Get parameters
        self.model_type = self.get_parameter('model_type').get_parameter_value().string_value
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.total_camera = self.get_parameter('total_camera').get_parameter_value().integer_value
        self.ai_rate = self.get_parameter('ai_rate').get_parameter_value().integer_value
        self.angular_offset = self.get_parameter('angular_offset').get_parameter_value().double_value
        
        # Validate model type
        if self.model_type not in self.MODEL_TYPES:
            self.get_logger().warn(f'Unknown model type: {self.model_type}, using standard')
            self.model_type = 'standard'
        
        # Adjust camera count based on model type
        if self.model_type in ['multi_cam', 'multi_cam_bgr']:
            if self.total_camera < 3:
                self.total_camera = 3
        else:
            self.total_camera = 1
        
        # Use map based on model type
        self.use_map = self.model_type not in ['no_map']
        
        # Get model path from config if not specified
        if not model_path:
            model_path = config.get("model_paths", {}).get(self.model_type, "")
        
        self.get_logger().info(f'Model type: {self.model_type}')
        self.get_logger().info(f'Model path: {model_path}')
        self.get_logger().info(f'Total cameras: {self.total_camera}')
        self.get_logger().info(f'Use map: {self.use_map}')
        
        # Initialize components
        self._init_state_variables()
        self._init_image_processing()
        self._init_ros_interfaces()
        self._init_onnx_session(model_path)
        self._init_control_loop()
        
        self.get_logger().info('Unified AI Model Node initialized!')
    
    def _init_state_variables(self):
        """Initialize state variables."""
        self.drive_mode = 2  # AI mode
        self.image = None
        self.routed_map = None
        self.images = {}
        self.image_flag = False
        self.map_flag = False
        self.map_time = 0.0
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.road_type = 0
        self.high_cmd = 0
        self.front_limit_speed = 1.0
        self.contermet = 0.0
        self.offset = self.angular_offset
        self.offset_flag = False
        self.crr_offset = self.angular_offset
        
        # Stuck handling
        self.is_stucked = False
        self.try_to_escape = False
        self.begin_limit_time = time.time()
        self.begin_contermet = -1.0
        self.begin_contermet_escape = -1.0
        
        # Drive control parameters
        drive_control = config.get("drive_control", {})
        self.stuck_wait_time = drive_control.get("stuck_wait_time", 2)
        self.back_speed = drive_control.get("backup_speed", -0.7)
        self.back_angular = drive_control.get("backup_angular", -0.08)
        self.escape_speed = drive_control.get("escape_speed", 1.5)
        self.escape_angular = drive_control.get("escape_angular", 0.03)
        self.move_back_distance = drive_control.get("move_back_distance", 15e-4)
    
    def _init_image_processing(self):
        """Initialize image processing components."""
        self.image_bridge = CvBridge()
        self.resize_dim = tuple(config.get("image_processing", {}).get("resize_dim", (256, 256)))
        self.default_map_path = os.path.join(config.get("map_dir", ""), "go_straight.jpg")
        
        # Camera topics
        self.camera_topics = []
        ros_topics = config.get("ros_topics", {})
        camera_config = ros_topics.get("camera", {})
        camera_names = ["front", "left", "right", "back"]
        
        for i in range(self.total_camera):
            topic = camera_config.get(camera_names[i], f"/camera_{camera_names[i]}/camera/image_raw/compressed")
            self.camera_topics.append(topic)
            self.images[topic] = None
    
    def _init_ros_interfaces(self):
        """Initialize ROS interfaces."""
        ros_topics = config.get("ros_topics", {})
        
        # QoS profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.VOLATILE
        )
        
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Callback groups
        self.sensor_cb_group = ReentrantCallbackGroup()
        self.control_cb_group = MutuallyExclusiveCallbackGroup()
        
        # Subscribe to cameras
        for topic in self.camera_topics:
            self.get_logger().info(f'Subscribing to: {topic}')
            self.create_subscription(
                CompressedImage,
                topic,
                lambda msg, t=topic: self._image_callback(msg, t),
                sensor_qos,
                callback_group=self.sensor_cb_group
            )
        
        # Other subscriptions
        self.create_subscription(
            DriveState,
            ros_topics.get("drive_state", "/drive_state"),
            self._drive_state_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        if self.use_map:
            self.create_subscription(
                Image,
                ros_topics.get("routed_map", "/routed_map"),
                self._routed_map_callback,
                sensor_qos,
                callback_group=self.sensor_cb_group
            )
        
        self.create_subscription(
            MapStatus,
            ros_topics.get("map_status", "/map_status"),
            self._status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Odometry,
            ros_topics.get("odom", "/odom"),
            self._odom_callback,
            sensor_qos,
            callback_group=self.sensor_cb_group
        )
        
        self.create_subscription(
            MotionStatus,
            ros_topics.get("motion_status", "/motion_stt"),
            self._motion_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            RobotStatus,
            ros_topics.get("robot_status", "/robot_status"),
            self._robot_status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Float32,
            ros_topics.get("robot_offset", "/robot_offset"),
            self._robot_offset_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        # Publisher
        self.lane_follow_pub = self.create_publisher(
            LaneFollowing,
            ros_topics.get("lane_follow_cmd", "/lane_follow_cmd"),
            reliable_qos
        )
    
    def _init_onnx_session(self, model_path: str):
        """Initialize ONNX Runtime session."""
        self.ort_session = None
        self.input_name = None
        self.route_name = None
        
        if not model_path or not os.path.exists(model_path):
            self.get_logger().error(f'Model not found: {model_path}')
            return
        
        try:
            onnx_config = config.get("onnx_config", {})
            trt_opts = onnx_config.get("tensorrt_options", {})
            
            providers = [
                ('TensorrtExecutionProvider', {
                    'device_id': trt_opts.get('device_id', 0),
                    'trt_max_workspace_size': trt_opts.get('trt_max_workspace_size', 3221225472),
                    'trt_engine_cache_enable': trt_opts.get('trt_engine_cache_enable', True),
                    'trt_fp16_enable': trt_opts.get('trt_fp16_enable', True)
                }),
                'CUDAExecutionProvider',
                'CPUExecutionProvider'
            ]
            
            self.ort_session = ort.InferenceSession(model_path, providers=providers)
            
            inputs = self.ort_session.get_inputs()
            self.input_name = inputs[0].name
            if len(inputs) > 1 and self.use_map:
                self.route_name = inputs[1].name
            
            self.get_logger().info(f'Providers: {self.ort_session.get_providers()}')
            self.get_logger().info(f'Inputs: {[inp.name for inp in inputs]}')
            
            # Model name for message
            self.model_name = "bc" if 'bc' in os.path.basename(model_path) else "umtn"
            
        except Exception as e:
            self.get_logger().error(f'ONNX init failed: {e}')
    
    def _init_control_loop(self):
        """Initialize control loop timer."""
        self.control_timer = self.create_timer(
            1.0 / self.ai_rate,
            self._control_loop,
            callback_group=self.control_cb_group
        )
    
    # Callbacks
    def _image_callback(self, msg: CompressedImage, topic: str):
        """Callback for camera images."""
        try:
            cv_image = self.image_bridge.compressed_imgmsg_to_cv2(msg)
            preprocessed = self._preprocess_image(cv_image)
            self.images[topic] = preprocessed
            if topic == self.camera_topics[0]:
                self.image = cv_image
                self.image_flag = True
        except Exception as e:
            self.get_logger().error(f'Image callback error: {e}')
    
    def _drive_state_callback(self, data: DriveState):
        self.drive_mode = data.drive_mode_state
    
    def _routed_map_callback(self, msg: Image):
        try:
            if msg.encoding in ['8UC3', 'bgr8']:
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'rgb8':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGB2BGR)
            elif msg.encoding == '8UC4':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGBA2BGR)
            self.map_flag = True
            self.map_time = time.time()
        except Exception as e:
            self.get_logger().error(f'Map callback error: {e}')
    
    def _status_callback(self, data: MapStatus):
        self.road_type = data.service
        self.high_cmd = data.high_cmd
    
    def _odom_callback(self, data):
        self.linear_x = data.twist.twist.linear.x
        self.angular_z = data.twist.twist.angular.z
    
    def _motion_callback(self, data: MotionStatus):
        self.front_limit_speed = data.threshold_linear_above
    
    def _robot_status_callback(self, data: RobotStatus):
        self.contermet = data.contermet_all
    
    def _robot_offset_callback(self, data: Float32):
        self.offset = data.data
        self.offset_flag = True
    
    # Image processing
    def _preprocess_image(self, image):
        """Preprocess single image."""
        image = cv2.resize(image, self.resize_dim)
        image = normalize(image, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        image = np.transpose(image, [2, 0, 1])
        return image
    
    def _get_input_images(self):
        """Get input images based on model type."""
        if self.total_camera == 1:
            if self.image is None:
                return None
            img = self._preprocess_image(self.image)
            return np.expand_dims(img, axis=0).astype(np.float32)
        else:
            # Multi-camera
            images = []
            for topic in self.camera_topics:
                if self.images[topic] is None:
                    return None
                images.append(self.images[topic])
            stacked = np.concatenate(images, axis=0)
            return np.expand_dims(stacked, axis=0).astype(np.float32)
    
    def _preprocess_map(self, routed_map):
        """Preprocess map."""
        h, w = routed_map.shape[:2]
        cy, cx = h // 2, w // 2
        routed_map = routed_map[cy-64:cy+64, cx-64:cx+64]
        routed_map = routed_map / 255.0
        routed_map = normalize(routed_map, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        routed_map = np.transpose(routed_map, [2, 0, 1]).astype(np.float32)
        return np.expand_dims(routed_map, axis=0).astype(np.float32)
    
    def _control_loop(self):
        """Main control loop."""
        # Check drive mode
        if self.drive_mode in [0, 3]:
            self.get_logger().info('Not in AI mode', throttle_duration_sec=5.0)
            return
        
        # Check images
        images_input = self._get_input_images()
        if images_input is None:
            self.get_logger().warn('Waiting for images...', throttle_duration_sec=2.0)
            return
        
        # Check map if needed
        if self.use_map:
            if not self.map_flag:
                if (time.time() - self.map_time) > 2.0:
                    if os.path.exists(self.default_map_path):
                        self.routed_map = cv2.imread(self.default_map_path, cv2.IMREAD_COLOR)
                    else:
                        self.get_logger().warn('Waiting for map...', throttle_duration_sec=2.0)
                        return
        
        # Prepare message
        lane_follow_msg = LaneFollowing()
        lane_follow_msg.model_name = getattr(self, 'model_name', 'umtn')
        
        # Handle stuck state
        if self._handle_stuck_state(lane_follow_msg):
            return
        
        start_time = time.time()
        
        # Update offset
        if self.offset != self.crr_offset and self.offset_flag:
            self.offset_flag = False
            self.crr_offset = self.offset
        
        # Run inference
        if self.ort_session is None:
            self.get_logger().error('ONNX session not initialized')
            return
        
        try:
            ort_inputs = {self.input_name: images_input}
            if self.route_name and self.routed_map is not None:
                ort_inputs[self.route_name] = self._preprocess_map(self.routed_map)
            
            outputs = self.ort_session.run(None, ort_inputs)
            linear_vel = float(outputs[0][0][0])
            angular_vel = float(outputs[1][0][0])
        except Exception as e:
            self.get_logger().error(f'Inference error: {e}')
            return
        
        # Apply offset and post-processing
        angular_vel += self.crr_offset
        angular_vel = py_clip(angular_vel, -0.7, 0.7)
        
        # Handle road types
        if self.road_type == 3:
            linear_vel = min(linear_vel, 0.5)
        elif self.road_type == 2:
            linear_vel = min(linear_vel, 0.7)
        
        # Handle escape
        if self.try_to_escape:
            if (self.contermet - self.begin_contermet_escape < 0.005) and (self.front_limit_speed < 2):
                angular_vel += self.escape_angular
                linear_vel = min(linear_vel, self.escape_speed)
            else:
                self.try_to_escape = False
                self.begin_contermet_escape = -1.0
        
        # Set message
        lane_follow_msg.lane_follow_ready = 1
        lane_follow_msg.lane_follow_vel.linear.x = linear_vel
        lane_follow_msg.lane_follow_vel.angular.z = angular_vel
        
        # Safety check
        if lane_follow_msg.lane_follow_vel.linear.x < self.linear_x - 1.75 and self.linear_x > 2:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0
        
        # Publish
        self.lane_follow_pub.publish(lane_follow_msg)
        
        # Log
        running_time = time.time() - start_time
        fps = 1.0 / running_time if running_time > 0 else 0
        self.get_logger().info(
            f'AV: {angular_vel:.3f} | LV: {linear_vel:.3f} | FPS: {fps:.2f}',
            throttle_duration_sec=0.5
        )
        
        # Reset flags
        self.image_flag = False
        self.map_flag = False
    
    def _handle_stuck_state(self, lane_follow_msg: LaneFollowing) -> bool:
        """Handle stuck state. Returns True if stuck handling published message."""
        # Check if stuck
        if self.front_limit_speed <= 0.5:
            if not self.is_stucked:
                if time.time() - self.begin_limit_time > self.stuck_wait_time:
                    self.is_stucked = True
        else:
            self.begin_limit_time = time.time()
        
        # Handle backup
        if self.is_stucked and self.front_limit_speed < 1.5:
            if self.begin_contermet == -1:
                self.begin_contermet = self.contermet
            
            travel_distance = self.contermet - self.begin_contermet
            if travel_distance < self.move_back_distance:
                lane_follow_msg.lane_follow_ready = 1
                lane_follow_msg.lane_follow_vel.linear.x = self.back_speed * max(
                    (self.move_back_distance - travel_distance) / self.move_back_distance, 0.3
                )
                lane_follow_msg.lane_follow_vel.angular.z = self.back_angular
                self.lane_follow_pub.publish(lane_follow_msg)
                self.get_logger().info('Robot backing up')
                return True
            else:
                if self.is_stucked:
                    self.try_to_escape = True
                    self.begin_contermet_escape = self.contermet
                self.is_stucked = False
                self.begin_contermet = -1.0
        else:
            if self.is_stucked:
                self.try_to_escape = True
                self.begin_contermet_escape = self.contermet
            self.is_stucked = False
            self.begin_contermet = -1.0
        
        return False


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    try:
        node = UnifiedAIModelNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        
        try:
            executor.spin()
        finally:
            executor.shutdown()
            node.destroy_node()
    except Exception as e:
        print(f'Error: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
