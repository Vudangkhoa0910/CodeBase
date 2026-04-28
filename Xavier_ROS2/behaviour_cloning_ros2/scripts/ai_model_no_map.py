#!/usr/bin/env python3
"""
AI Model No Map - Behaviour Cloning for Bulldog01 (ROS2)
Ported from ROS1: ai_model_no_map.py
"""

import os
import time
import cv2
import numpy as np
import onnxruntime as ort
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String, Float32
from sensor_msgs.msg import NavSatFix, Image, CompressedImage, Imu
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge

from cargobot_msgs.msg import DriveState, Safety
from cargobot_msgs.msg import LaneFollowing
from cargobot_msgs.msg import GlobalPath
from cargobot_msgs.msg import MapStatus, MotionStatus, RobotStatus


MODEL_FOLDER = "models"
MODEL_PATH = '/ros2_ws/src/behaviour_cloning_ros2/models/bulldog_sumtn_adaptive_full_demo_ocp3_v1_v24_256_e59_a100_bgr.onnx'

RESIZE_DIM = (256, 256)
AI_RATE = 40
ANGULAR_OFFSET = -0.001  # for bulldog_sumtn_adaptive_full_ocp_pnk_v3_v3_256_e75_a100_bgr

DEBUG = False

py_clip = lambda x, l, u: l if x < l else u if x > u else x


def center_crop(img, dim):
    """Returns center cropped image"""
    width, height = img.shape[1], img.shape[0]
    crop_width = dim[0] if dim[0] < img.shape[1] else img.shape[1]
    crop_height = dim[1] if dim[1] < img.shape[0] else img.shape[0]

    mid_x, mid_y = int(width / 2), int(height / 2)
    cw2, ch2 = int(crop_width / 2), int(crop_height / 2)
    crop_img = img[mid_y - ch2:mid_y + ch2, mid_x - cw2:mid_x + cw2]
    return crop_img


def normalize_cv2(img, mean, denominator):
    if mean.shape and len(mean) != 4 and mean.shape != img.shape:
        mean = np.array(mean.tolist() + [0] * (4 - len(mean)), dtype=np.float64)
    if not denominator.shape:
        denominator = np.array([denominator.tolist()] * 4, dtype=np.float64)
    elif len(denominator) != 4 and denominator.shape != img.shape:
        denominator = np.array(denominator.tolist() + [1] * (4 - len(denominator)), dtype=np.float64)

    img = np.ascontiguousarray(img.astype("float32"))
    cv2.subtract(img, mean.astype(np.float64), img)
    cv2.multiply(img, denominator.astype(np.float64), img)
    return img


def normalize_numpy(img, mean, denominator):
    img = img.astype(np.float32)
    img -= mean
    img *= denominator
    return img


def normalize(img, mean, std, max_pixel_value=255.0):
    mean = np.array(mean, dtype=np.float32)
    mean *= max_pixel_value

    std = np.array(std, dtype=np.float32)
    std *= max_pixel_value

    denominator = np.reciprocal(std, dtype=np.float32)

    if img.ndim == 3 and img.shape[-1] == 3:
        return normalize_cv2(img, mean, denominator)
    return normalize_numpy(img, mean, denominator)


def convert_rad_to_degree(rad):
    rad = (rad + np.pi) % (2 * np.pi)
    deg = math.degrees(rad)
    deg = max(0, min(deg, 360))
    return np.int64(deg)


def convert_map_color(input_map):
    new_map = np.full(input_map.shape, [255, 0, 0])
    L_limit = np.array([0, 0, 0])
    U_limit = np.array([70, 70, 70])
    black_mask = cv2.inRange(input_map, L_limit, U_limit)

    L_limit = np.array([150, 150, 150])
    U_limit = np.array([255, 255, 255])
    white_mask = cv2.inRange(input_map, L_limit, U_limit)

    new_map[black_mask > 0] = [255, 255, 255]
    new_map[white_mask > 0] = [0, 0, 0]

    return new_map


def adjust_steering_angle_base_on_speed(crr_speed, angular_vel, crr_offset):
    real_crr_offset = 0
    if crr_speed < 1.5:
        real_crr_offset = crr_offset
        if angular_vel > 0:
            angular_vel *= 1.8
        else:
            angular_vel *= 1.3

    elif crr_speed < 2.2:
        real_crr_offset = crr_offset * 0.9
        if angular_vel > 0:
            angular_vel *= 1.6
        else:
            angular_vel *= 1.2

    elif crr_speed < 3:
        real_crr_offset = crr_offset * 0.75
        if angular_vel > 0:
            angular_vel *= 1.5
        else:
            angular_vel *= 1.1

    elif crr_speed < 3.5:
        real_crr_offset = crr_offset * 0.65
        angular_vel *= 1.3

    else:
        angular_vel *= 1.2
        real_crr_offset = crr_offset * 0.55

    angular_vel += real_crr_offset
    return angular_vel, real_crr_offset


class AIModelNoMapNode(Node):
    """AI Model No Map Node for Bulldog01"""

    def __init__(self):
        super().__init__('ai_model_no_map')

        # Declare parameters
        self.declare_parameter('model_path', MODEL_PATH)
        self.declare_parameter('ai_rate', AI_RATE)
        self.declare_parameter('angular_offset', ANGULAR_OFFSET)
        self.declare_parameter('debug', DEBUG)

        self.model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.ai_rate = self.get_parameter('ai_rate').get_parameter_value().integer_value
        self.angular_offset = self.get_parameter('angular_offset').get_parameter_value().double_value
        self.debug = self.get_parameter('debug').get_parameter_value().bool_value

        # QoS profile
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # State variables
        self.lane_follow_ready = 1
        self.drive_mode = 2  # Drive mode: 0~RC  1~Tele  2~AI
        self.image_bridge = CvBridge()
        self.map_bridge = CvBridge()
        self.image = None
        self.imu = None
        self.global_path = None
        self.yaw = None
        self.gps_error = None
        self.routed_map = None
        self.time_stamp = 0
        self.linear_x = 0
        self.angular_z = 0
        self.old_time = 0
        self.old_seq = 0
        self.seq = 0
        self.image_flag = False
        self.map_flag = False
        self.offset_flag = False
        self.map_time = 0
        self.road_type = 0
        self.road_width = 0
        self.high_cmd = 0
        self.front_limit_speed = 1
        self.rear_limit_speed = -1
        self.contermet = 0
        self.offset = self.angular_offset
        self.roll = 0.0
        self.pitch = 0.0

        self.last_lane_following = LaneFollowing()

        # Subscribers
        self.create_subscription(DriveState, '/drive_state', self.drive_state_callback, 10)
        self.create_subscription(CompressedImage, '/camera_front/camera/image_raw/compressed',
                                 self.compressed_image_callback, qos)
        self.create_subscription(Image, '/routed_map', self.routed_map_callback, qos)
        self.create_subscription(MapStatus, '/map_status', self.status_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos)
        self.create_subscription(MotionStatus, '/motion_stt', self.motion_callback, 10)
        self.create_subscription(RobotStatus, '/robot_status', self.robot_status_callback, 10)
        self.create_subscription(Float32, '/robot_offset', self.robot_offset_callback, 10)

        # Publisher
        self.pub_lane_follow_cmd = self.create_publisher(LaneFollowing, '/lane_follow_cmd', 10)

        # Initialize ONNX Runtime session
        self.init_onnx_session()

        # Timer for main loop
        self.timer = self.create_timer(1.0 / self.ai_rate, self.timer_callback)

        # State for stuck detection
        self.is_stucked = False
        self.try_to_escape = False
        self.start_to_turn_left = False
        self.begin_limit_time = time.time()
        self.begin_contermet = -1
        self.begin_contermet_escape = -1
        self.begin_contermet_left_turn = -1
        self.move_back_distance = 15e-4  # km
        self.stuck_wait_time = 2  # seconds
        self.back_speed = -0.7
        self.back_angular = -0.08
        self.escape_speed = 1.5
        self.travel_distance = 0
        self.escape_angular = 0.03
        self.crr_offset = self.angular_offset

        self.get_logger().info(f'AI Model No Map Node initialized with model: {self.model_path}')

    def init_onnx_session(self):
        """Initialize ONNX Runtime session"""
        ort_option = {
            'device_id': 0,
            'trt_max_workspace_size': 3221225472,
            'trt_engine_cache_enable': True,
            'trt_fp16_enable': True
        }

        self.ort_session = ort.InferenceSession(self.model_path, providers=[
            ('TensorrtExecutionProvider', ort_option),
            'CUDAExecutionProvider',
        ])

        self.get_logger().info('---' * 5)
        self.get_logger().info("Available providers:")
        for provider in self.ort_session.get_providers():
            self.get_logger().info(provider)
        self.get_logger().info('---' * 5)

        if 'bc' in self.model_path.split('/')[-1]:
            self.model_name = "bc"
        else:
            self.model_name = self.model_path.split('/')[-1][:-21]

        self.input_name = self.ort_session.get_inputs()[0].name
        self.route_name = self.ort_session.get_inputs()[1].name

    def drive_state_callback(self, msg):
        try:
            self.drive_mode = msg.drive_mode_state
        except Exception as e:
            self.get_logger().error(f'Drive state callback error: {e}')

    def odom_callback(self, msg):
        self.linear_x = msg.twist.twist.linear.x
        self.angular_z = msg.twist.twist.angular.z

    def motion_callback(self, msg):
        self.front_limit_speed = msg.threshold_linear_above
        self.rear_limit_speed = msg.threshold_linear_below

    def robot_status_callback(self, msg):
        self.contermet = msg.contermet_all

    def robot_offset_callback(self, msg):
        self.offset = msg.data
        self.offset_flag = True

    def gps_error_callback(self, msg):
        try:
            gps_error = (msg.position_covariance[0] + msg.position_covariance[4]) * 0.5
            self.gps_error = gps_error
        except Exception as e:
            self.get_logger().error(f'GPS error callback error: {e}')

    def image_callback(self, msg):
        try:
            self.image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            secs = msg.header.stamp.sec
            nsecs = msg.header.stamp.nanosec
            self.old_time = self.time_stamp
            self.time_stamp = secs + nsecs * 1e-9
        except Exception as e:
            self.get_logger().error(f'Image callback error: {e}')

    def compressed_image_callback(self, msg):
        try:
            self.image = self.image_bridge.compressed_imgmsg_to_cv2(msg)
            secs = msg.header.stamp.sec
            nsecs = msg.header.stamp.nanosec
            self.old_time = self.time_stamp
            self.time_stamp = secs + nsecs * 1e-9
            self.image_flag = True
        except Exception as e:
            self.get_logger().error(f'Compressed image callback error: {e}')

    def routed_map_callback(self, msg):
        try:
            if msg.encoding == '8UC3':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            elif msg.encoding == '8UC1':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            elif msg.encoding == '8UC4':
                self.routed_map = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                self.routed_map = cv2.cvtColor(self.routed_map, cv2.COLOR_RGBA2BGR)
            else:
                self.get_logger().error(f"Unsupported encoding: {msg.encoding}")
                return

            self.map_flag = True
            self.map_time = time.time()

        except Exception as e:
            self.get_logger().error(f"Error converting ROS Image to OpenCV Image: {e}")

    def euler_from_quaternion(self, x, y, z, w):
        """Convert quaternion to euler angles"""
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

    def status_callback(self, msg):
        try:
            self.road_type = msg.service
            self.road_width = msg.width_of_path
            self.high_cmd = msg.high_cmd
        except Exception as e:
            self.get_logger().error(f'Status callback error: {e}')

    def imu_callback(self, msg):
        try:
            roll, pitch, yaw = self.euler_from_quaternion(
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w
            )
            self.roll = np.float32(roll)
            self.pitch = np.float32(pitch)
            self.yaw = np.float32(yaw)
        except Exception as e:
            self.get_logger().error(f'IMU callback error: {e}')

    def process_grid_map(self, global_path):
        def get_global_path(gp):
            gp = np.array(gp, dtype=np.float32)
            gp = gp[11:]  # trigger
            return gp

        return get_global_path(global_path)

    def global_path_callback(self, msg):
        try:
            self.global_path = self.process_grid_map(eval(msg.array_path))
        except Exception as e:
            self.get_logger().error(f'Global path callback error: {e}')

    @staticmethod
    def finetune(angular_velocity, linear_velocity, ratio):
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

    def timer_callback(self):
        """Main processing loop"""
        # Stop AI if in RC mode (0) or joystick mode (3)
        if self.drive_mode == 0 or self.drive_mode == 3:
            if not self.debug:
                self.get_logger().info(f"Not in AI mode. Current drive state = {self.drive_mode}", throttle_duration_sec=2.0)
                return

        # Get image from subscriber
        image = self.image
        routed_map = self.routed_map

        if self.debug:
            image = np.random.randint(255, size=(RESIZE_DIM[0], RESIZE_DIM[1], 3), dtype=np.uint8)
            routed_map = np.random.randint(255, size=(160, 160, 3), dtype=np.uint8)

        if not self.image_flag:
            self.pub_lane_follow_cmd.publish(self.last_lane_following)
            return

        if not self.map_flag and not self.debug:
            if (time.time() - self.map_time) > 2:
                routed_map = cv2.imread("/ros2_ws/src/behaviour_cloning_ros2/map/go_straight.jpg", cv2.IMREAD_COLOR)
                self.get_logger().warn("Using default map!", throttle_duration_sec=5.0)

        # Check if robot is stuck by obstacle ahead
        if self.front_limit_speed <= 0.5:
            if not self.is_stucked:
                if time.time() - self.begin_limit_time > self.stuck_wait_time:
                    self.is_stucked = True
        else:
            self.begin_limit_time = time.time()

        self.is_stucked = False  # Disabled for now

        # Try to move back when robot got stuck
        lane_follow_msg = LaneFollowing()
        lane_follow_msg.model_name = self.model_name

        if self.is_stucked and self.front_limit_speed < 1.5:
            if self.begin_contermet == -1:
                self.begin_contermet = self.contermet

            self.travel_distance = self.contermet - self.begin_contermet
            if self.travel_distance < self.move_back_distance:
                lane_follow_msg.lane_follow_ready = 1
                lane_follow_msg.lane_follow_vel.linear.x = self.back_speed * max(
                    (self.move_back_distance - self.travel_distance) / self.move_back_distance, 0.3)
                lane_follow_msg.lane_follow_vel.angular.z = self.back_angular
                self.pub_lane_follow_cmd.publish(lane_follow_msg)
                self.get_logger().info("Robot is moving backward")
                return
            else:
                if self.is_stucked:
                    self.try_to_escape = True
                    self.begin_contermet_escape = self.contermet
                self.is_stucked = False
                self.begin_contermet = -1
        else:
            if self.is_stucked:
                self.try_to_escape = True
                self.begin_contermet_escape = self.contermet
            self.is_stucked = False
            self.begin_contermet = -1

        lane_follow_msg.stuck_camera = 0

        start_time = time.time()

        # Process image
        H, W, _ = image.shape
        image = cv2.resize(image, (256, 256))
        image = normalize(image, mean=(0.485, 0.456, 0.406), std=(0.229, 0.224, 0.225))
        image = np.transpose(image, [2, 0, 1])
        image = np.expand_dims(image, axis=0).astype(np.float32)

        # Process routed map
        if routed_map is not None:
            routed_map = routed_map[80 - 64:80 + 64, 80 - 64:80 + 64]
            routed_map = routed_map / 255.0
            routed_map = normalize(routed_map, mean=(0.485, 0.456, 0.406), std=(0.229, 0.224, 0.225))
            routed_map = np.transpose(routed_map, [2, 0, 1]).astype(np.float32)
            routed_map = np.expand_dims(routed_map, axis=0).astype(np.float32)
        else:
            routed_map = np.zeros((1, 3, 128, 128), dtype=np.float32)

        # Run inference
        ort_inputs = {self.input_name: image, self.route_name: routed_map}
        ort_outputs = self.ort_session.run(None, ort_inputs)
        pred_lv = ort_outputs[0]
        pred_av = ort_outputs[1]

        linear_vel = pred_lv[0][0]
        angular_vel = pred_av[0][0]

        if self.offset != self.crr_offset and self.offset_flag:
            self.offset_flag = False
            self.crr_offset = self.offset

        angular_vel, real_crr_offset = adjust_steering_angle_base_on_speed(
            self.linear_x, angular_vel, self.crr_offset)

        angular_vel = py_clip(angular_vel, -0.7, 0.7)

        if self.road_type == 3:  # barrier
            linear_vel = min(linear_vel, 0.5)
        elif self.road_type == 2:  # speed bump
            linear_vel = min(linear_vel, 1.0)

        if self.try_to_escape:
            if (self.contermet - self.begin_contermet_escape < 0.005) and (self.front_limit_speed < 2):
                angular_vel += self.escape_angular
                linear_vel = min(linear_vel, self.escape_speed)
            else:
                self.try_to_escape = False
                self.begin_contermet_escape = -1
        else:
            if self.start_to_turn_left:
                self.get_logger().info("Try to slow down when turning left")
                if time.time() - self.begin_contermet_left_turn < 2:
                    if self.linear_x < 1.5:
                        linear_vel = min(linear_vel, 0.5)
                    else:
                        linear_vel = 0
                else:
                    self.start_to_turn_left = False
                    self.begin_contermet_left_turn = -1
            elif abs(self.angular_z) > 0.15:
                self.get_logger().info(f"Try to slow down when turning left because steering angle is {self.angular_z}")
                self.start_to_turn_left = True
                self.begin_contermet_left_turn = time.time()
                if self.linear_x < 1.5:
                    linear_vel = min(linear_vel, 0.5)
                else:
                    linear_vel = 0

        lane_follow_msg.lane_follow_ready = 1
        lane_follow_msg.lane_follow_vel.linear.x = linear_vel
        lane_follow_msg.lane_follow_vel.angular.z = angular_vel
        lane_follow_msg.lane_follow_vel.angular.y = real_crr_offset

        if lane_follow_msg.lane_follow_vel.linear.x < self.linear_x - 1.75 and self.linear_x > 2:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0

        running_time = time.time() - start_time
        final_fps = 1 / running_time if running_time > 0 else 0
        self.get_logger().info(f'AV: {angular_vel:.4f} | LV: {linear_vel:.4f} | FPS: {final_fps:.2f} | Time: {running_time:.3f}')

        if self.debug:
            lane_follow_msg.lane_follow_vel.linear.x = 0.0
            lane_follow_msg.lane_follow_vel.angular.z = 0.0

        self.last_lane_following = lane_follow_msg
        self.pub_lane_follow_cmd.publish(lane_follow_msg)

        self.image_flag = False
        self.map_flag = False


def main(args=None):
    rclpy.init(args=args)
    node = AIModelNoMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
