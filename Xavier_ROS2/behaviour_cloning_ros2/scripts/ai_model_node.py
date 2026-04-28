#!/usr/bin/env python3
"""
AI Model Node for ROS2 - Single camera AI model for lane following.

This node implements AI-based lane following using a single front camera
with optional routed map input.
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
    from behaviour_cloning_ros2.image_processing import normalize, preprocess_image_bgr
except ImportError:
    from config import config
    from image_processing import normalize, preprocess_image_bgr


def py_clip(x, l, u):
    """Clip value x to range [l, u]."""
    return l if x < l else u if x > u else x


class AIModelNode(Node):
    """
    ROS2 Node for single-camera AI model lane following.
    """
    
    def __init__(self):
        super().__init__('ai_model_node')
        
        # Declare parameters
        self.declare_parameter('model_path', '')
        self.declare_parameter('ai_rate', 40)
        self.declare_parameter('angular_offset', 0.005)
        self.declare_parameter('use_map', True)
        
        # Get parameters
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.ai_rate = self.get_parameter('ai_rate').get_parameter_value().integer_value
        self.angular_offset = self.get_parameter('angular_offset').get_parameter_value().double_value
        self.use_map = self.get_parameter('use_map').get_parameter_value().bool_value
        
        # Use config if parameter not set
        if not model_path:
            model_path = config.get("model_paths", {}).get("standard", "")
        
        self.get_logger().info(f'Model path: {model_path}')
        self.get_logger().info(f'AI Rate: {self.ai_rate} Hz')
        self.get_logger().info(f'Use map: {self.use_map}')
        
        # Image processing
        self.image_bridge = CvBridge()
        self.resize_dim = tuple(config.get("image_processing", {}).get("resize_dim", (256, 256)))
        
        # State variables
        self.drive_mode = 2  # AI mode by default
        self.image = None
        self.routed_map = None
        self.image_flag = False
        self.map_flag = False
        self.map_time = 0.0
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.road_type = 0
        self.front_limit_speed = 1.0
        self.contermet = 0.0
        self.offset = self.angular_offset
        self.offset_flag = False
        
        # Get topics from config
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
        
        # Subscribers
        camera_topics = ros_topics.get("camera", {})
        self.create_subscription(
            CompressedImage,
            camera_topics.get("front", "/camera_front/camera/image_raw/compressed"),
            self.image_callback,
            sensor_qos,
            callback_group=self.sensor_cb_group
        )
        
        self.create_subscription(
            DriveState,
            ros_topics.get("drive_state", "/drive_state"),
            self.drive_state_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        if self.use_map:
            self.create_subscription(
                Image,
                ros_topics.get("routed_map", "/routed_map"),
                self.routed_map_callback,
                sensor_qos,
                callback_group=self.sensor_cb_group
            )
        
        self.create_subscription(
            MapStatus,
            ros_topics.get("map_status", "/map_status"),
            self.status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Odometry,
            ros_topics.get("odom", "/odom"),
            self.odom_callback,
            sensor_qos,
            callback_group=self.sensor_cb_group
        )
        
        self.create_subscription(
            MotionStatus,
            ros_topics.get("motion_status", "/motion_stt"),
            self.motion_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            RobotStatus,
            ros_topics.get("robot_status", "/robot_status"),
            self.robot_status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Float32,
            ros_topics.get("robot_offset", "/robot_offset"),
            self.robot_offset_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        # Publisher
        self.lane_follow_pub = self.create_publisher(
            LaneFollowing,
            ros_topics.get("lane_follow_cmd", "/lane_follow_cmd"),
            reliable_qos
        )
        
        # Initialize ONNX session
        self.ort_session = self._init_onnx_session(model_path)
        
        if self.ort_session:
            inputs = self.ort_session.get_inputs()
            self.input_name = inputs[0].name
            self.route_name = inputs[1].name if len(inputs) > 1 and self.use_map else None
            self.get_logger().info(f'Model inputs: {[inp.name for inp in inputs]}')
        
        # Model name for message
        self.model_name = "bc" if model_path and 'bc' in os.path.basename(model_path) else "umtn"
        
        # Control state
        self.is_stucked = False
        self.begin_limit_time = time.time()
        self.crr_offset = self.angular_offset
        
        # Drive control parameters
        drive_control = config.get("drive_control", {})
        self.stuck_wait_time = drive_control.get("stuck_wait_time", 2)
        self.back_speed = drive_control.get("backup_speed", -0.7)
        
        # Default map
        self.default_map_path = os.path.join(config.get("map_dir", ""), "go_straight.jpg")
        
        # Control timer
        self.control_timer = self.create_timer(
            1.0 / self.ai_rate,
            self.control_loop,
            callback_group=self.control_cb_group
        )
        
        self.get_logger().info('AI Model Node initialized!')
    
    def _init_onnx_session(self, model_path: str):
        """Initialize ONNX Runtime session."""
        if not model_path or not os.path.exists(model_path):
            self.get_logger().error(f'Model not found: {model_path}')
            return None
        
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
            
            session = ort.InferenceSession(model_path, providers=providers)
            self.get_logger().info(f'Providers: {session.get_providers()}')
            return session
        except Exception as e:
            self.get_logger().error(f'ONNX init failed: {e}')
            return None
    
    def image_callback(self, msg: CompressedImage):
        """Callback for camera image."""
        try:
            self.image = self.image_bridge.compressed_imgmsg_to_cv2(msg)
            self.image_flag = True
        except Exception as e:
            self.get_logger().error(f'Image callback error: {e}')
    
    def drive_state_callback(self, data: DriveState):
        """Callback for drive state."""
        self.drive_mode = data.drive_mode_state
    
    def routed_map_callback(self, msg: Image):
        """Callback for routed map."""
        try:
            if msg.encoding == '8UC3':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'bgr8':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'rgb8':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGB2BGR)
            elif msg.encoding == '8UC4':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGBA2BGR)
            else:
                self.get_logger().error(f'Unsupported encoding: {msg.encoding}')
                return
            self.map_flag = True
            self.map_time = time.time()
        except Exception as e:
            self.get_logger().error(f'Map callback error: {e}')
    
    def status_callback(self, data: MapStatus):
        """Callback for map status."""
        self.road_type = data.service
    
    def odom_callback(self, data):
        """Callback for odometry."""
        self.linear_x = data.twist.twist.linear.x
        self.angular_z = data.twist.twist.angular.z
    
    def motion_callback(self, data: MotionStatus):
        """Callback for motion status."""
        self.front_limit_speed = data.threshold_linear_above
    
    def robot_status_callback(self, data: RobotStatus):
        """Callback for robot status."""
        self.contermet = data.contermet_all
    
    def robot_offset_callback(self, data: Float32):
        """Callback for robot offset."""
        self.offset = data.data
        self.offset_flag = True
    
    def preprocess_image(self, image):
        """Preprocess image for inference."""
        image = cv2.resize(image, self.resize_dim)
        image = normalize(image, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        image = np.transpose(image, [2, 0, 1])
        return np.expand_dims(image, axis=0).astype(np.float32)
    
    def preprocess_map(self, routed_map):
        """Preprocess map for inference."""
        routed_map = routed_map[80-64:80+64, 80-64:80+64]
        routed_map = routed_map / 255.0
        routed_map = normalize(routed_map, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        routed_map = np.transpose(routed_map, [2, 0, 1]).astype(np.float32)
        return np.expand_dims(routed_map, axis=0).astype(np.float32)
    
    def control_loop(self):
        """Main control loop."""
        # Check drive mode
        if self.drive_mode == 0 or self.drive_mode == 3:
            self.get_logger().info('Not in AI mode', throttle_duration_sec=5.0)
            return
        
        # Check image
        if not self.image_flag or self.image is None:
            self.get_logger().warn('Waiting for image...', throttle_duration_sec=2.0)
            return
        
        # Check map if needed
        if self.use_map and not self.map_flag:
            if (time.time() - self.map_time) > 2.0:
                if os.path.exists(self.default_map_path):
                    self.routed_map = cv2.imread(self.default_map_path, cv2.IMREAD_COLOR)
                else:
                    self.get_logger().warn('Waiting for map...', throttle_duration_sec=2.0)
                    return
        
        # Prepare message
        lane_follow_msg = LaneFollowing()
        lane_follow_msg.model_name = self.model_name
        
        start_time = time.time()
        
        # Preprocess inputs
        image_input = self.preprocess_image(self.image)
        
        # Update offset
        if self.offset != self.crr_offset and self.offset_flag:
            self.offset_flag = False
            self.crr_offset = self.offset
        
        # Run inference
        if self.ort_session is None:
            self.get_logger().error('ONNX session not initialized')
            return
        
        try:
            ort_inputs = {self.input_name: image_input}
            if self.route_name and self.routed_map is not None:
                ort_inputs[self.route_name] = self.preprocess_map(self.routed_map)
            
            outputs = self.ort_session.run(None, ort_inputs)
            linear_vel = float(outputs[0][0][0])
            angular_vel = float(outputs[1][0][0])
        except Exception as e:
            self.get_logger().error(f'Inference error: {e}')
            return
        
        # Apply offset and clip
        angular_vel += self.crr_offset
        angular_vel = py_clip(angular_vel, -0.7, 0.7)
        
        # Handle road types
        if self.road_type == 3:  # Barrier
            linear_vel = min(linear_vel, 0.5)
        elif self.road_type == 2:  # Speed bump
            linear_vel = min(linear_vel, 0.7)
        
        # Set message
        lane_follow_msg.lane_follow_ready = 1
        lane_follow_msg.lane_follow_vel.linear.x = linear_vel
        lane_follow_msg.lane_follow_vel.angular.z = angular_vel
        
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


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    try:
        node = AIModelNode()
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
