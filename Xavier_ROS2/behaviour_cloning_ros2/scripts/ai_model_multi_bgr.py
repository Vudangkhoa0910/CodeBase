#!/usr/bin/env python3
"""
AI Model Multi-BGR Node for ROS2 - Multi-camera BGR model for lane following.

This node implements AI-based lane following using multiple cameras
with BGR color format models.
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

from std_msgs.msg import Float32, Int32
from sensor_msgs.msg import Image, CompressedImage
from nav_msgs.msg import Odometry

# Import custom messages
from cargobot_msgs_ros2.msg import DriveState, LaneFollowing, MapStatus, MotionStatus, RobotStatus

# Import local modules - use try/except for flexibility in installation
try:
    from behaviour_cloning_ros2.config import config
    from behaviour_cloning_ros2.steering_predictor import SteeringPredictor, py_clip
    from behaviour_cloning_ros2.image_processing import normalize
except ImportError:
    from config import config
    from steering_predictor import SteeringPredictor, py_clip
    from image_processing import normalize


class AIModelMultiBGRNode(Node):
    """
    ROS2 Node for multi-camera BGR AI model lane following.
    """
    
    def __init__(self):
        super().__init__('ai_model_multi_bgr')
        
        # Declare parameters
        self.declare_parameter('model_path', '')
        self.declare_parameter('total_camera', 3)
        self.declare_parameter('ai_rate', 40)
        self.declare_parameter('angular_offset', 0.005)
        
        # Get parameters
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.total_camera = self.get_parameter('total_camera').get_parameter_value().integer_value
        self.ai_rate = self.get_parameter('ai_rate').get_parameter_value().integer_value
        self.angular_offset = self.get_parameter('angular_offset').get_parameter_value().double_value
        
        # Use config if parameter not set
        if not model_path:
            model_path = config.get("model_paths", {}).get("multi_cam_bgr", "")
        if self.total_camera == 0:
            self.total_camera = config.get("system", {}).get("total_camera", 3)
        
        self.get_logger().info(f'Model path: {model_path}')
        self.get_logger().info(f'Total cameras: {self.total_camera}')
        self.get_logger().info(f'AI Rate: {self.ai_rate} Hz')
        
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
        
        # Callback groups for parallel processing
        self.sensor_cb_group = ReentrantCallbackGroup()
        self.control_cb_group = MutuallyExclusiveCallbackGroup()
        
        # Initialize steering predictor
        self.steering_predictor = SteeringPredictor(self, total_camera=self.total_camera)
        
        # Create subscriptions for each camera
        camera_topics = ros_topics.get("camera", {})
        camera_list = ["front", "left", "right", "back"]
        
        for idx in range(self.total_camera):
            camera_name = camera_list[idx]
            topic = camera_topics.get(camera_name, f"/camera_{camera_name}/camera/image_raw/compressed")
            self.get_logger().info(f'Subscribing to camera topic: {topic}')
            
            # Create subscription with lambda to capture topic name
            self.create_subscription(
                CompressedImage,
                topic,
                lambda msg, t=self.steering_predictor.topics[idx]: 
                    self.steering_predictor.multithread_image_callback(msg, t),
                sensor_qos,
                callback_group=self.sensor_cb_group
            )
        
        # Subscribe to other topics
        self.create_subscription(
            DriveState,
            ros_topics.get("drive_state", "/drive_state"),
            self.steering_predictor.drive_state_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Image,
            ros_topics.get("routed_map", "/routed_map"),
            self.steering_predictor.routed_map_callback,
            sensor_qos,
            callback_group=self.sensor_cb_group
        )
        
        self.create_subscription(
            MapStatus,
            ros_topics.get("map_status", "/map_status"),
            self.steering_predictor.status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Odometry,
            ros_topics.get("odom", "/odom"),
            self.steering_predictor.odom_callback,
            sensor_qos,
            callback_group=self.sensor_cb_group
        )
        
        self.create_subscription(
            MotionStatus,
            ros_topics.get("motion_status", "/motion_stt"),
            self.steering_predictor.motion_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            RobotStatus,
            ros_topics.get("robot_status", "/robot_status"),
            self.steering_predictor.robot_status_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        self.create_subscription(
            Float32,
            ros_topics.get("robot_offset", "/robot_offset"),
            self.steering_predictor.robot_offset_callback,
            reliable_qos,
            callback_group=self.control_cb_group
        )
        
        # Publisher
        self.lane_follow_pub = self.create_publisher(
            LaneFollowing,
            ros_topics.get("lane_follow_cmd", "/lane_follow_cmd"),
            reliable_qos
        )
        
        # Initialize ONNX Runtime session
        self.ort_session = self._init_onnx_session(model_path)
        
        # Get model info
        if self.ort_session:
            self.input_name = self.ort_session.get_inputs()[0].name
            self.route_name = self.ort_session.get_inputs()[1].name if len(self.ort_session.get_inputs()) > 1 else None
            self.get_logger().info(f'Model inputs: {[inp.name for inp in self.ort_session.get_inputs()]}')
        
        # Determine model name for message
        if model_path and 'bc' in os.path.basename(model_path):
            self.model_name = "bc"
        else:
            self.model_name = "umtn"
        
        # Control state variables
        self.is_stucked = False
        self.try_to_escape = False
        self.start_to_turn_left = False
        self.begin_limit_time = time.time()
        self.begin_contermet = -1.0
        self.begin_contermet_escape = -1.0
        self.begin_contermet_left_turn = -1.0
        self.crr_offset = self.angular_offset
        
        # Drive control parameters
        drive_control = config.get("drive_control", {})
        self.move_back_distance = drive_control.get("move_back_distance", 15e-4)
        self.stuck_wait_time = drive_control.get("stuck_wait_time", 2)
        self.back_speed = drive_control.get("backup_speed", -0.7)
        self.back_angular = drive_control.get("backup_angular", -0.08)
        self.escape_speed = drive_control.get("escape_speed", 1.5)
        self.escape_angular = drive_control.get("escape_angular", 0.03)
        
        # Default map path
        self.default_map_path = os.path.join(
            config.get("map_dir", ""),
            "go_straight.jpg"
        )
        
        # Create timer for main control loop
        self.control_timer = self.create_timer(
            1.0 / self.ai_rate,
            self.control_loop,
            callback_group=self.control_cb_group
        )
        
        self.get_logger().info('AI Model Multi-BGR Node initialized successfully!')
    
    def _init_onnx_session(self, model_path: str):
        """
        Initialize ONNX Runtime session.
        
        Args:
            model_path: Path to the ONNX model file
            
        Returns:
            ONNX Runtime session or None if failed
        """
        if not model_path or not os.path.exists(model_path):
            self.get_logger().error(f'Model file not found: {model_path}')
            return None
        
        try:
            onnx_config = config.get("onnx_config", {})
            tensorrt_options = onnx_config.get("tensorrt_options", {})
            
            ort_options = {
                'device_id': tensorrt_options.get('device_id', 0),
                'trt_max_workspace_size': tensorrt_options.get('trt_max_workspace_size', 3221225472),
                'trt_engine_cache_enable': tensorrt_options.get('trt_engine_cache_enable', True),
                'trt_fp16_enable': tensorrt_options.get('trt_fp16_enable', True)
            }
            
            providers = [
                ('TensorrtExecutionProvider', ort_options),
                'CUDAExecutionProvider',
                'CPUExecutionProvider'
            ]
            
            session = ort.InferenceSession(model_path, providers=providers)
            
            self.get_logger().info('---' * 5)
            self.get_logger().info('Available providers:')
            for provider in session.get_providers():
                self.get_logger().info(f'  {provider}')
            self.get_logger().info('---' * 5)
            
            return session
            
        except Exception as e:
            self.get_logger().error(f'Failed to initialize ONNX session: {e}')
            return None
    
    def control_loop(self):
        """Main control loop for AI-based lane following."""
        sp = self.steering_predictor
        
        # Check drive mode - stop AI if in RC mode (0) or joystick mode (3)
        if sp.drive_mode == 0 or sp.drive_mode == 3:
            self.get_logger().info('Not in AI mode', throttle_duration_sec=5.0)
            return
        
        # Check if all camera images received
        if not sp.check_all_images_received():
            self.get_logger().warn('Waiting for camera images...', throttle_duration_sec=2.0)
            return
        
        # Check routed map
        if not sp.map_flag:
            if (time.time() - sp.map_time) > 2.0:
                # Use default map if available
                if os.path.exists(self.default_map_path):
                    sp.routed_map = cv2.imread(self.default_map_path, cv2.IMREAD_COLOR)
                    self.get_logger().warn('Using default map', throttle_duration_sec=5.0)
                else:
                    self.get_logger().warn('Waiting for routed map...', throttle_duration_sec=2.0)
                    return
        
        # Create lane following message
        lane_follow_msg = LaneFollowing()
        lane_follow_msg.model_name = self.model_name
        
        # Check if robot is stuck by obstacle ahead
        if sp.front_limit_speed <= 0.5:
            if not self.is_stucked:
                if time.time() - self.begin_limit_time > self.stuck_wait_time:
                    self.is_stucked = True
        else:
            self.begin_limit_time = time.time()
        
        # Try to move back when robot got stuck
        if self.is_stucked and sp.front_limit_speed < 1.5:
            if self.begin_contermet == -1:
                self.begin_contermet = sp.contermet
            
            travel_distance = sp.contermet - self.begin_contermet
            if travel_distance < self.move_back_distance:
                lane_follow_msg.lane_follow_ready = 1
                lane_follow_msg.lane_follow_vel.linear.x = self.back_speed * max(
                    (self.move_back_distance - travel_distance) / self.move_back_distance, 0.3
                )
                lane_follow_msg.lane_follow_vel.angular.z = self.back_angular
                self.lane_follow_pub.publish(lane_follow_msg)
                self.get_logger().info('Robot is moving backward')
                return
            else:
                if self.is_stucked:
                    self.try_to_escape = True
                    self.begin_contermet_escape = sp.contermet
                self.is_stucked = False
                self.begin_contermet = -1.0
        else:
            if self.is_stucked:
                self.try_to_escape = True
                self.begin_contermet_escape = sp.contermet
            self.is_stucked = False
            self.begin_contermet = -1.0
        
        lane_follow_msg.stuck_camera = 0
        
        # Get stacked images
        start_time = time.time()
        images = sp.stack_images()
        
        # Update offset if changed
        if sp.offset != self.crr_offset and sp.offset_flag:
            sp.offset_flag = False
            self.crr_offset = sp.offset
        
        # Process routed map
        routed_map = sp.routed_map
        if routed_map is None:
            self.get_logger().warn('Routed map is None', throttle_duration_sec=2.0)
            return
        
        # Crop and preprocess map
        routed_map = routed_map[80-64:80+64, 80-64:80+64]
        routed_map = routed_map / 255.0
        routed_map = normalize(routed_map, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
        routed_map = np.transpose(routed_map, [2, 0, 1]).astype(np.float32)
        routed_map = np.expand_dims(routed_map, axis=0).astype(np.float32)
        
        # Run inference
        if self.ort_session is None:
            self.get_logger().error('ONNX session not initialized')
            return
        
        try:
            ort_inputs = {self.input_name: images}
            if self.route_name:
                ort_inputs[self.route_name] = routed_map
            
            ort_outputs = self.ort_session.run(None, ort_inputs)
            pred_lv = ort_outputs[0]
            pred_av = ort_outputs[1]
            
            linear_vel = pred_lv[0][0]
            angular_vel = pred_av[0][0]
            
        except Exception as e:
            self.get_logger().error(f'Inference error: {e}')
            return
        
        # Apply offset
        angular_vel += self.crr_offset
        angular_vel = py_clip(angular_vel, -0.7, 0.7)
        
        # Handle road conditions
        if sp.road_type == 3:  # Barrier
            linear_vel = min(linear_vel, 0.5)
        elif sp.road_type == 2:  # Speed bump
            linear_vel = min(linear_vel, 0.7)
        
        # Handle escape behavior
        if self.try_to_escape:
            if (sp.contermet - self.begin_contermet_escape < 0.005) and (sp.front_limit_speed < 2):
                angular_vel += self.escape_angular
                linear_vel = min(linear_vel, self.escape_speed)
            else:
                self.try_to_escape = False
                self.begin_contermet_escape = -1.0
        else:
            # Handle turn slowdown
            if self.start_to_turn_left:
                if time.time() - self.begin_contermet_left_turn < 2:
                    if sp.linear_x < 1.5:
                        linear_vel = min(linear_vel, 0.5)
                    else:
                        linear_vel = 0.0
                else:
                    self.start_to_turn_left = False
                    self.begin_contermet_left_turn = -1.0
            elif abs(sp.angular_z) > 0.15:
                self.start_to_turn_left = True
                self.begin_contermet_left_turn = time.time()
                if sp.linear_x < 1.5:
                    linear_vel = min(linear_vel, 0.5)
                else:
                    linear_vel = 0.0
        
        # Set message values
        lane_follow_msg.lane_follow_ready = 1
        lane_follow_msg.lane_follow_vel.linear.x = float(linear_vel)
        lane_follow_msg.lane_follow_vel.angular.z = float(angular_vel)
        
        # Additional safety check
        if lane_follow_msg.lane_follow_vel.linear.x < sp.linear_x - 1.75 and sp.linear_x > 2:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0
        
        # Publish command
        self.lane_follow_pub.publish(lane_follow_msg)
        sp.last_lane_following = lane_follow_msg
        
        # Log info
        running_time = time.time() - start_time
        fps = 1.0 / running_time if running_time > 0 else 0
        self.get_logger().info(
            f'AV: {angular_vel:.3f} | LV: {linear_vel:.3f} | FPS: {fps:.2f} | Time: {running_time:.3f}',
            throttle_duration_sec=0.5
        )
        
        # Reset flags
        sp.image_flag = False
        sp.map_flag = False


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)
    
    try:
        node = AIModelMultiBGRNode()
        
        # Use multi-threaded executor for parallel callback processing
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
