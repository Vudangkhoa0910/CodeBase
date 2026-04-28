#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
import numpy as np
import can
import csv
import time
import datetime
import os
from scipy.signal import medfilt
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist 
from nav_msgs.msg import Odometry
from cargobot_msgs.msg import JoystickControl, MotionControl, LaneFollowing, DriveState
from collections import deque
import statistics

ROBOT_WIDTH = 0.7                   # In meter
SONAR_EFFECTIVE_RANGE = 1.0         # In meter
VERTICAL_LIDAR_UPPER_BOUND = 1.0    # Including flag
VERTICAL_LIDAR_LOWER_BOUND = 0.3    # Lidar position height
VERTICAL_LIDAR_POSITION_X = 0.2     # Distance from center of front wheel axis to the lidar
LIDAR_DATA_RANGE_SHAPE = 228        # Total size of ranges is 456; we're using 180 degrees of the front scan
LIDAR_MAX_RANGE = 4.5               # Lidar Maximum range for lidar_up
# LIDAR_DOWN_MAX_RANGE = 2.0          # Lidar Maximum range for lidar_down - Not using Lidar Down
POSITION_UP = 1
POSITION_DOWN = -1
LIDAR_NOISE_LOWER_BOUND = 0.1
LIDAR_MEDFILT_KERNEL_SIZE = 5       # Median filter kernel size
SAFETY_LEFT_BOUND_MIN = 0.1         # In meter
SAFETY_RIGHT_BOUND_MIN = 0.2        # In meter
SAFETY_LEFT_BOUND_MAX = 0.3         # in meter
SAFETY_RIGHT_BOUND_MAX = 0.4        # in meter
SAFETY_REACT_TIME = 0.5             # Safety reaction time in seconds
STOP_DISTANCE = 0.8                 # Stop distance in meters
STOP_DISTANCE_BACKWARD = 0.4        # Stop distance for backward (sonar back measures ground ~0.67m)
SLOWDOWN_DISTANCE_FORWARD = LIDAR_MAX_RANGE - 0.5     # Slowdown distance in meters
SLOWDOWN_DISTANCE_BACKWARD = 2.0    # Slowdown distance in meters
MAX_SPEED_FORWARD = 3.5             # Maximum speed in m/s
MAX_SPEED_BACKWARD = -2.0           # Maximum speed in m/s
MAX_SAFETY_SPEED_FORWARD = 2.0      # Maximum speed in m/s
MAX_SAFETY_SPEED_BACKWARD = -1.0    # Maximum speed in m/s
LIDAR_STOP_COUNT_ITER_LIM = 2
LIDAR_FRAMES_TO_COMFIRM = 11        # 2
SONAR_FRAMES_TO_CONFIRM = 11        # The sonar will update fresh value each 5 interation of control loop. 
CONTROL_LOOP_FREQ = 50              # Hz
interface = 'socketcan'
default_channel = 'can0'
ID_MSG1 = 0x101
ID_MSG2 = 0x102

class AsymmetricRateOfChangeFilter:
    def __init__(self, fast_rate=7.0, slow_rate=1.0, threshold=2.0):
        self.fast_rate = fast_rate
        self.slow_rate = slow_rate
        self.threshold = threshold
        self.last_value = None
        self.last_timestamp = None
        self.valid_history = deque(maxlen=8)
        self.transition_history = deque(maxlen=3)
    
    def update(self, new_value, timestamp):
        if self.last_value is None:
            self.last_value = new_value
            self.last_timestamp = timestamp
            self.valid_history.append(new_value)
            return new_value
        
        dt = timestamp - self.last_timestamp
        if dt <= 0:
            return self.last_value
        
        is_high_to_low = (self.last_value > self.threshold and new_value <= self.threshold)
        is_low_to_high = (self.last_value <= self.threshold and new_value > self.threshold)
        
        if is_high_to_low:
            max_rate = self.fast_rate
        elif is_low_to_high:
            max_rate = self.slow_rate
        else:
            max_rate = self.slow_rate
        
        max_change = max_rate * dt
        actual_change = abs(new_value - self.last_value)
        
        if actual_change > max_change:
            if is_high_to_low:
                return self._apply_safety_filter(new_value)
            else:
                if len(self.valid_history) >= 3:
                    filtered_value = statistics.median(list(self.valid_history))
                else:
                    filtered_value = self.last_value
                return filtered_value
        else:
            self.last_value = new_value
            self.last_timestamp = timestamp
            self.valid_history.append(new_value)
            return new_value
    
    def _apply_safety_filter(self, new_value):
        if len(self.valid_history) < 3:
            self.last_value = new_value
            self.valid_history.append(new_value)
            return new_value
        
        recent_values = list(self.valid_history)[-3:]
        if all(v > self.threshold for v in recent_values) and 0.1 <= new_value <= 2.0:
            self.last_value = new_value
            self.valid_history.append(new_value)
            return new_value
        
        historical_median = statistics.median(recent_values)
        blended_value = 0.7 * new_value + 0.3 * historical_median
        self.last_value = blended_value
        self.valid_history.append(blended_value)
        return blended_value

class MultiSonar:
    def __init__(self, node):
        self.node = node
        self.node.declare_parameter('channel', default_channel)
        self.node.declare_parameter('sonar.A', '')
        self.node.declare_parameter('sonar.B', '')
        self.node.declare_parameter('sonar.C', '')
        self.node.declare_parameter('sonar.D', '')
        self.node.declare_parameter('sonar.E', '')
        self.node.declare_parameter('sonar.F', '')
        
        channel = self.node.get_parameter('channel').get_parameter_value().string_value
        
        self.sonar_mapping = {
            'A': self.node.get_parameter('sonar.A').get_parameter_value().string_value,
            'B': self.node.get_parameter('sonar.B').get_parameter_value().string_value,
            'C': self.node.get_parameter('sonar.C').get_parameter_value().string_value,
            'D': self.node.get_parameter('sonar.D').get_parameter_value().string_value,
            'E': self.node.get_parameter('sonar.E').get_parameter_value().string_value,
            'F': self.node.get_parameter('sonar.F').get_parameter_value().string_value,
        }
        self.sonar_mapping = {k: v for k, v in self.sonar_mapping.items() if v}
            
        try:
            self.bus = can.Bus(channel=channel, interface=interface)
        except can.CanError:
            self.node.get_logger().error("CAN error: Failed to initialize CAN bus.")
            rclpy.shutdown()
        
        self.sonar_data = {
            "A": 0.0,
            "B": 0.0,
            "C": 0.0,
            "D": 0.0,
            "E": 0.0,
            "F": 0.0
        }
        self.mapped_sonar_data = {}
        self.timer = self.node.create_timer(1.0/100, self.timer_sonar_callback)

    def timer_sonar_callback(self):
        self.parserCANMsg()

    def updateMappedData(self):
        for letter, mapped_name in self.sonar_mapping.items():
            if letter in self.sonar_data:
                self.mapped_sonar_data[mapped_name] = self.sonar_data[letter]

    def parserCANMsg(self):
        msg = self.bus.recv(timeout=0.02)
        if (msg is not None) and (msg.arbitration_id == ID_MSG1):
            self.sonar_data["A"] = int.from_bytes(msg.data[0:2], byteorder='big', signed=False) / 1000.0
            self.sonar_data["B"] = int.from_bytes(msg.data[2:4], byteorder='big', signed=False) / 1000.0
            self.sonar_data["C"] = int.from_bytes(msg.data[4:6], byteorder='big', signed=False) / 1000.0
            self.sonar_data["D"] = int.from_bytes(msg.data[6:8], byteorder='big', signed=False) / 1000.0
            msg = self.bus.recv(timeout=0.02)
            if (msg is not None) and (msg.arbitration_id == ID_MSG2):
                self.sonar_data["E"] = int.from_bytes(msg.data[0:2], byteorder='big', signed=False) / 1000.0
                self.sonar_data["F"] = int.from_bytes(msg.data[2:4], byteorder='big', signed=False) / 1000.0
        self.updateMappedData()

class VerticalLaserScanHandler:
    def __init__(self, node):
        self.node = node
        self.subscriber = self.node.create_subscription(
            LaserScan, '/lidar2D_front_left', self.callback, 10)
        self.ranges = []
        H = np.empty((LIDAR_DATA_RANGE_SHAPE, ))
        H[:(LIDAR_DATA_RANGE_SHAPE // 2)] = VERTICAL_LIDAR_UPPER_BOUND
        H[(LIDAR_DATA_RANGE_SHAPE // 2):] = VERTICAL_LIDAR_LOWER_BOUND
        self.angles = np.linspace(0, np.pi, LIDAR_DATA_RANGE_SHAPE).reshape(LIDAR_DATA_RANGE_SHAPE, )
        self.boundary_array = np.abs(H / np.cos(self.angles))
        self.boundary_array = np.where(self.boundary_array > LIDAR_MAX_RANGE, LIDAR_MAX_RANGE, self.boundary_array)
        self.min_distance = 0.0
        self.asymmetric_filter = AsymmetricRateOfChangeFilter(fast_rate=50.0, slow_rate=4.0, threshold=3.5)
        self.timer = self.node.create_timer(1.0/20, self.timer_vertical_lidar_callback)

    def callback(self, scan_msg):
        self.ranges = scan_msg.ranges

    def timer_vertical_lidar_callback(self):
        self.process_data()

    def remove_noise_abnormal_value(self, data, min_length=5):
        valid_mask = (data != LIDAR_MAX_RANGE)
        valid_indices = np.where(valid_mask)[0]
        if valid_indices.size == 0:
            return data
        segments = np.split(valid_indices, np.where(np.diff(valid_indices) != 1)[0] + 1)
        for seg in segments:
            if len(seg) < min_length:
                data[seg] = LIDAR_MAX_RANGE
        return data

    def process_data(self):
        ranges_array = np.array(self.ranges)
        ranges_array = np.round(ranges_array, 3)
        ranges_array[np.isnan(ranges_array)] = LIDAR_MAX_RANGE
        ranges_array[ranges_array > LIDAR_MAX_RANGE] = LIDAR_MAX_RANGE
        ranges_array = self.remove_noise_abnormal_value(ranges_array)
        if ranges_array.size >= LIDAR_DATA_RANGE_SHAPE:
            first_part = ranges_array[:(LIDAR_DATA_RANGE_SHAPE // 2)]
            last_part = ranges_array[-(LIDAR_DATA_RANGE_SHAPE // 2):]
            reshaped_range_array = np.concatenate((last_part, first_part)).reshape((LIDAR_DATA_RANGE_SHAPE, ))
            filtered_range_array = medfilt(reshaped_range_array, kernel_size=LIDAR_MEDFILT_KERNEL_SIZE)
            filtered_range_array[filtered_range_array > self.boundary_array] = 0.0
            distance_array = filtered_range_array * np.sin(self.angles)
            positive_distances = distance_array[distance_array > 0]
            if positive_distances.size > 0:
                self.min_distance = np.min(positive_distances)
                timestamp = self.node.get_clock().now().nanoseconds / 1e9
                self.min_distance = self.asymmetric_filter.update(self.min_distance, timestamp)
            else:
                self.node.get_logger().info("No positive distance values found.")

class HorizontalLaserScanHandler:
    def __init__(self, node, topic_name, position):
        self.node = node
        self.position = position
        self.subscriber = self.node.create_subscription(
            LaserScan, topic_name, self.callback, 10)
        self.ranges = []
        self.filtered_range_array = []
        self.timer = self.node.create_timer(1.0/20, self.timer_horizontal_lidar_callback)

    def callback(self, scan_msg):
        self.ranges = scan_msg.ranges

    def timer_horizontal_lidar_callback(self):
        self.process_data()

    def remove_noise_abnormal_value(self, data, min_length=5):
        valid_mask = (data != LIDAR_MAX_RANGE)
        valid_indices = np.where(valid_mask)[0]
        if valid_indices.size == 0:
            return data
        segments = np.split(valid_indices, np.where(np.diff(valid_indices) != 1)[0] + 1)
        for seg in segments:
            if len(seg) < min_length:
                data[seg] = LIDAR_MAX_RANGE
        return data

    def process_data(self):
        ranges_array = np.array(self.ranges)
        ranges_array = np.round(ranges_array, 3)
        ranges_array[np.isnan(ranges_array)] = LIDAR_MAX_RANGE
        if self.position == POSITION_UP:
            ranges_array[ranges_array > LIDAR_MAX_RANGE] = LIDAR_MAX_RANGE
        # Commented out Lidar Down processing - not using this device
        # elif self.position == POSITION_DOWN:
        #     ranges_array[ranges_array > LIDAR_DOWN_MAX_RANGE] = LIDAR_MAX_RANGE
        ranges_array = self.remove_noise_abnormal_value(ranges_array)
        if ranges_array.size >= LIDAR_DATA_RANGE_SHAPE:
            first_part = ranges_array[:(LIDAR_DATA_RANGE_SHAPE // 2)]
            last_part = ranges_array[-(LIDAR_DATA_RANGE_SHAPE // 2):]
            reshaped_range_array = np.concatenate((last_part, first_part))
            if self.position == POSITION_UP:
                reshaped_range_array = reshaped_range_array.reshape((LIDAR_DATA_RANGE_SHAPE, ))
            # Commented out Lidar Down processing - not using this device
            # elif self.position == POSITION_DOWN:
            #     reshaped_range_array = reshaped_range_array.reshape((LIDAR_DATA_RANGE_SHAPE, ))[::-1]
            self.filtered_range_array = medfilt(reshaped_range_array, kernel_size=LIDAR_MEDFILT_KERNEL_SIZE)
            # Commented out Lidar Down processing - not using this device
            # if self.position == POSITION_DOWN:
            #     if self.filtered_range_array.size > 0:
            #         min_distance = np.min(self.filtered_range_array)
            #     else:
            #         self.node.get_logger().info("No positive distance values found.")

class SafetyAndMotionControl(Node):
    def __init__(self):
        super().__init__('safety_sensor')
        
        self.safety_activated = False
        self.joy_velocity = 0.0
        self.joy_steering_angle = 0.0
        self.joy_front_wheel_angle = np.pi/2.0
        self.odom_velocity = 0.0
        self.odom_front_wheel_angle_in_polar_coord = np.pi/2.0
        self.motion_ctr_msg = MotionControl()
        self.ai_msg = LaneFollowing()
        self.drive_state_msg = DriveState()
        self.theta_origin_array = np.linspace(0, np.pi, LIDAR_DATA_RANGE_SHAPE).reshape(LIDAR_DATA_RANGE_SHAPE, 1)
        
        # ROS2 subscribers
        self.motion_control_sub = self.create_subscription(
            MotionControl, '/motion_control', self.motion_control_callback, 10)
        self.joystick_control_sub = self.create_subscription(
            JoystickControl, '/joystick_control', self.joy_callback, 10)
        self.lane_follow_sub = self.create_subscription(
            LaneFollowing, '/lane_follow_cmd', self.ai_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.drive_state_sub = self.create_subscription(
            DriveState, '/drive_state', self.drive_state_callback, 10)
        
        # ROS2 publisher - Same as ROS1: safety_directly publishes /cmd_vel
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cmd_vel_msg = Twist()
        
        # Initialize components
        self.multiSonar = MultiSonar(self)
        self.verticalLaserScanHandler = VerticalLaserScanHandler(self)
        self.upHorizontalLaserScanHandler = HorizontalLaserScanHandler(self, '/lidar2D_front_up', POSITION_UP)
        # Lidar Down - enabled for monitoring only (not used in safety decisions)
        self.downHorizontalLaserScanHandler = HorizontalLaserScanHandler(self, '/lidar2D_front_down', POSITION_DOWN)
        
        # PID controller for velocity control
        # kp=0.0: Disable PID, use direct joystick values (no acceleration boost)
        # kp=0.5: Enable PID, adds 50% boost for faster acceleration (original behavior)
        self.pid_controller = PIDController(kp=0.0, ki=0.0, kd=0.0, dt=(1.0/CONTROL_LOOP_FREQ), command_limits=(MAX_SPEED_BACKWARD, MAX_SPEED_FORWARD), direction_threshold=0.1)
        self.current_theta_origin = self.theta_origin_array.flatten()
        self.current_r_origin = np.zeros(LIDAR_DATA_RANGE_SHAPE)
        self.current_theta_in_path = np.array([])
        self.current_r_in_path = np.array([])
        self.is_obstacle = True
        self.safety_front_nearest_object = 0.0
        self.forward_velocity_limit = 0.0
        self.backward_velocity_limit = 0.0
        self.lidar_up_stop_count_iter = 0
        # Commented out Lidar Down variables - not using this device
        # self.lidar_down_stop_count_iter = 0
        self.lidar_vertical_stop_count_iter = 0
        self.lidar_up_pre_temp_min_value = 0.0
        # Commented out Lidar Down variables - not using this device
        # self.lidar_down_pre_temp_min_value = 0.0
        self.lidar_vertical_pre_temp_min_value = 0.0
        self.lidar_up_nearest_object = 0.0
        self.lidar_down_nearest_object = 0.0
        self.lidar_vertical_nearest_object = 0.0
        self.lidar_suspect_count = 0
        self.sonar_suspect_count = 0
        self._log_print_counter = 0
        
        # CSV logging setup
        time_str = datetime.datetime.now().strftime("%Y%m%d_%H_%M_%S")
        csv_dir = "/embed_stack/src/log/safety_test"
        csv_filename = f"{csv_dir}/safety_data_{time_str}.csv"
        fallback_csv_filename = f"/tmp/safety_data_{time_str}.csv"
        try:
            os.makedirs(csv_dir, exist_ok=True)
            self.csv_file = open(csv_filename, 'a', newline='')
        except (OSError, IOError) as e:
            self.get_logger().warning(f"Failed to open CSV file at {csv_filename}: {e}. Using fallback path {fallback_csv_filename}")
            try:
                self.csv_file = open(fallback_csv_filename, 'a', newline='')
            except (OSError, IOError) as e:
                self.get_logger().error(f"Failed to open fallback CSV file at {fallback_csv_filename}: {e}. Disabling CSV logging.")
                self.csv_file = None
                self.csv_writer = None
                return
        self.csv_writer = csv.writer(self.csv_file)
        header = ['timestamp', 'is_obstacle', 'safety_activated', 'sonar_front_up', 'sonar_front_left', 'sonar_front_right', 'sonar_back', 
                  'lidar_up_nearest', 'lidar_vertical_nearest', 'safety_front_nearest', 
                  'odom_velocity', 'forward_velocity_limit', 'backward_velocity_limit', 'cmd_vel_linear_x']
        self.csv_writer.writerow(header)
        self.csv_file.flush()
        
        # ROS2 timer
        self.timer = self.create_timer(1.0/CONTROL_LOOP_FREQ, self.timer_motion_control_callback)

    def motion_control_callback(self, motion_ctr_msg):
        self.motion_ctr_msg = motion_ctr_msg
        
    def drive_state_callback(self, drive_state_msg):
        self.drive_state_msg = drive_state_msg

    def joy_callback(self, joy_msg):
        self.joy_velocity = joy_msg.joystick_vel_cmd.linear.x
        self.joy_steering_angle = joy_msg.joystick_vel_cmd.angular.z
        self.joy_front_wheel_angle = joy_msg.joystick_vel_cmd.angular.z + np.pi/2.0

    def ai_callback(self, ai_msg):
        self.ai_msg = ai_msg

    def odom_callback(self, odom_msg):
        self.odom_velocity = odom_msg.twist.twist.linear.x
        self.odom_front_wheel_angle_in_polar_coord = odom_msg.twist.twist.angular.z + np.pi/2.0

    def timer_motion_control_callback(self):
        self.motion_control()

    def get_object_in_vertical_lidar_range(self, lidar):
        min_distance = lidar.min_distance
        if (self.odom_velocity >= 0) & (self.odom_velocity <= MAX_SAFETY_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound =(ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        elif (self.odom_velocity >= 0) & (self.odom_velocity > MAX_SAFETY_SPEED_FORWARD) & (self.odom_velocity < MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_LEFT_BOUND_MAX - SAFETY_LEFT_BOUND_MIN) + SAFETY_LEFT_BOUND_MIN)
            safety_right_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_RIGHT_BOUND_MAX - SAFETY_RIGHT_BOUND_MIN) + SAFETY_RIGHT_BOUND_MIN)
        elif (self.odom_velocity >= 0) & (self.odom_velocity >= MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MAX
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MAX
        else:
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        x_left = safety_left_bound - VERTICAL_LIDAR_POSITION_X
        y_left = min_distance
        x_right = -(safety_right_bound + VERTICAL_LIDAR_POSITION_X)
        y_right = min_distance
        theta_left = np.arctan2(y_left, x_left)
        theta_right = np.arctan2(y_right, x_right)
        if (theta_left < self.odom_front_wheel_angle_in_polar_coord) & (theta_right > self.odom_front_wheel_angle_in_polar_coord) & (min_distance > 0.0):
            _temp_min_value = min_distance
        else:
            _temp_min_value = LIDAR_MAX_RANGE
        if (_temp_min_value < STOP_DISTANCE):
            if (_temp_min_value != self.lidar_vertical_pre_temp_min_value):
                self.lidar_vertical_stop_count_iter = (self.lidar_vertical_stop_count_iter + 1) if (self.lidar_vertical_stop_count_iter < 100) else 100
            else:
                self.lidar_vertical_stop_count_iter = self.lidar_vertical_stop_count_iter
            if self.lidar_vertical_stop_count_iter >= LIDAR_STOP_COUNT_ITER_LIM:
                _safety_front_nearest_object = _temp_min_value
            else:
                _safety_front_nearest_object = SLOWDOWN_DISTANCE_FORWARD
        else:
            _safety_front_nearest_object = _temp_min_value
            self.lidar_vertical_stop_count_iter = 0
        self.lidar_vertical_pre_temp_min_value = _temp_min_value
        return _safety_front_nearest_object

    def get_object_in_horizontal_lidar_range(self, lidar):
        r_origin_array = lidar.filtered_range_array
        lidar_position = lidar.position
        if r_origin_array is None or len(r_origin_array) == 0:
            # Downgraded to debug: front_up lidar physically removed, empty data is expected
            self.get_logger().debug("Empty sensor data provided to get_object_in_front_path")
            # If a horizontal lidar is not present (e.g. front_up removed),
            # treat it as unavailable instead of forcing STOP_DISTANCE.
            return LIDAR_MAX_RANGE, np.array([])
        r_origin_array = np.array(r_origin_array).reshape(self.theta_origin_array.shape)
        if (self.odom_velocity >= 0) & (self.odom_velocity <= MAX_SAFETY_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound =(ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        elif (self.odom_velocity >= 0) & (self.odom_velocity > MAX_SAFETY_SPEED_FORWARD) & (self.odom_velocity < MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_LEFT_BOUND_MAX - SAFETY_LEFT_BOUND_MIN) + SAFETY_LEFT_BOUND_MIN)
            safety_right_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_RIGHT_BOUND_MAX - SAFETY_RIGHT_BOUND_MIN) + SAFETY_RIGHT_BOUND_MIN)
        elif (self.odom_velocity >= 0) & (self.odom_velocity >= MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MAX
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MAX
        else:
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        theta_left_array = np.arctan2(
            r_origin_array * np.sin(self.theta_origin_array),
            r_origin_array * np.cos(self.theta_origin_array) + safety_left_bound
        )
        theta_right_array = np.arctan2(
            r_origin_array * np.sin(self.theta_origin_array),
            r_origin_array * np.cos(self.theta_origin_array) - safety_right_bound
        )
        evaluate_array = np.hstack((
            r_origin_array, 
            self.theta_origin_array, 
            theta_left_array, 
            theta_right_array
        ))
        in_path_mask = (evaluate_array[:, 2] < self.odom_front_wheel_angle_in_polar_coord) & (evaluate_array[:, 3] > self.odom_front_wheel_angle_in_polar_coord) & (evaluate_array[:, 0] > 0.0)
        object_in_path_array = evaluate_array[in_path_mask]
        
        if lidar_position == POSITION_UP:
            _stop_count_iter = self.lidar_up_stop_count_iter
            _pre_temp_min_value = self.lidar_up_pre_temp_min_value
        else:  # POSITION_DOWN (monitoring only)
            _stop_count_iter = 0
            _pre_temp_min_value = 0.0
        if object_in_path_array.size > 0:
            _r_in_path = object_in_path_array[:, 0]
            _temp_min_value = np.min(_r_in_path)
            if (_temp_min_value < STOP_DISTANCE):
                if (_temp_min_value != _pre_temp_min_value):
                    _stop_count_iter = (_stop_count_iter + 1) if (_stop_count_iter < 100) else 100
                else:
                    _stop_count_iter = _stop_count_iter
                if _stop_count_iter >= LIDAR_STOP_COUNT_ITER_LIM:
                    _safety_front_nearest_object = _temp_min_value
                else:
                    if _r_in_path[_r_in_path > STOP_DISTANCE].size > 0:
                        _safety_front_nearest_object = np.min(_r_in_path[_r_in_path > STOP_DISTANCE])
                    else:
                        _safety_front_nearest_object = STOP_DISTANCE
            else:
                _safety_front_nearest_object = _temp_min_value
                _stop_count_iter = 0
            _pre_temp_min_value = _temp_min_value
        else:
            _safety_front_nearest_object = STOP_DISTANCE
        if lidar_position == POSITION_UP:
            self.lidar_up_stop_count_iter = _stop_count_iter
            self.lidar_up_pre_temp_min_value = _pre_temp_min_value
        # Commented out Lidar Down handling - not using this device
        # elif lidar_position == POSITION_DOWN:
        #     self.lidar_down_stop_count_iter = _stop_count_iter
        #     self.lidar_down_pre_temp_min_value = _pre_temp_min_value
        return _safety_front_nearest_object, object_in_path_array
  
    def limit_forward_velocity(self):
        if self.is_obstacle:
            limit_distance = STOP_DISTANCE + (SAFETY_REACT_TIME * self.odom_velocity)
            if (self.safety_front_nearest_object < SLOWDOWN_DISTANCE_FORWARD) and (limit_distance < SLOWDOWN_DISTANCE_FORWARD):
                _safety_front_nearest_object = np.clip(self.safety_front_nearest_object, limit_distance, SLOWDOWN_DISTANCE_FORWARD)
                self.forward_velocity_limit = (_safety_front_nearest_object - limit_distance) / (SLOWDOWN_DISTANCE_FORWARD - limit_distance) * MAX_SAFETY_SPEED_FORWARD
            else:
                self.forward_velocity_limit = MAX_SPEED_FORWARD
        else:
            self.forward_velocity_limit = MAX_SPEED_FORWARD
    
    def limit_backward_velocity(self):
        limit_distance = STOP_DISTANCE + (SAFETY_REACT_TIME * abs(self.odom_velocity))
        safety_back_nearest_object = np.clip(self.multiSonar.mapped_sonar_data["back"], limit_distance, SLOWDOWN_DISTANCE_BACKWARD)
        if (safety_back_nearest_object < SLOWDOWN_DISTANCE_BACKWARD) and (limit_distance < SLOWDOWN_DISTANCE_BACKWARD):
            self.backward_velocity_limit = (safety_back_nearest_object - limit_distance) / (SLOWDOWN_DISTANCE_BACKWARD - limit_distance) * MAX_SAFETY_SPEED_BACKWARD
        else:
            self.backward_velocity_limit = MAX_SAFETY_SPEED_BACKWARD
   
    def fuse_lidars_and_sonars(self):
        min_sonar = np.min([self.multiSonar.mapped_sonar_data["front_up"], self.multiSonar.mapped_sonar_data["front_left"], self.multiSonar.mapped_sonar_data["front_right"]])
        self.lidar_up_nearest_object, up_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.upHorizontalLaserScanHandler)
        # Commented out Lidar Down - not using this device
        # self.lidar_down_nearest_object, down_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.downHorizontalLaserScanHandler)
        self.lidar_vertical_nearest_object = self.get_object_in_vertical_lidar_range(self.verticalLaserScanHandler)
        # Modified to exclude Lidar Down from minimum calculation
        min_lidar = np.min([self.lidar_up_nearest_object, self.lidar_vertical_nearest_object])

        if min_lidar < SLOWDOWN_DISTANCE_FORWARD:
            self.lidar_suspect_count += 1
            if self.lidar_suspect_count >= LIDAR_FRAMES_TO_COMFIRM:
                fused_dist = min_lidar
                return True, fused_dist
            else:
                return False, min_lidar
        else:
            self.lidar_suspect_count = 0

        return False, min_lidar
   
    # def fuse_lidars_and_sonars(self):
    #     min_sonar = np.min([self.multiSonar.mapped_sonar_data["front_up"], self.multiSonar.mapped_sonar_data["front_left"], self.multiSonar.mapped_sonar_data["front_right"]])
    #     self.lidar_up_nearest_object, up_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.upHorizontalLaserScanHandler)
    #     # Commented out Lidar Down - not using this device
    #     # self.lidar_down_nearest_object, down_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.downHorizontalLaserScanHandler)
    #     self.lidar_vertical_nearest_object = self.get_object_in_vertical_lidar_range(self.verticalLaserScanHandler)
    #     # Modified to exclude Lidar Down from minimum calculation
    #     min_lidar = np.min([self.lidar_up_nearest_object, self.lidar_vertical_nearest_object])
    #     # if (min_sonar < SONAR_EFFECTIVE_RANGE) and (min_lidar < SLOWDOWN_DISTANCE_FORWARD):
    #     #     self.lidar_suspect_count = 0
    #     #     self.sonar_suspect_count = 0
    #     #     fused_dist = min(min_sonar, min_lidar)
    #     #     return True, fused_dist
    #     # if min_sonar < SONAR_EFFECTIVE_RANGE and min_lidar >= SLOWDOWN_DISTANCE_FORWARD:
    #     #     self.sonar_suspect_count += 1
    #     #     if self.sonar_suspect_count >= SONAR_FRAMES_TO_CONFIRM:
    #     #         fused_dist = min_sonar
    #     #         return True, fused_dist
    #     #     else:
    #     #         return False, min_sonar
    #     # else:
    #     #     self.sonar_suspect_count = 0
    #     # if min_lidar < SLOWDOWN_DISTANCE_FORWARD and min_sonar >= SONAR_EFFECTIVE_RANGE:
    #     #     self.lidar_suspect_count += 1
    #     #     if self.lidar_suspect_count >= LIDAR_FRAMES_TO_COMFIRM:
    #     #         fused_dist = min_lidar
    #     #         return True, fused_dist
    #     #     else:
    #     #         return False, min_lidar
    #     # else:
    #     #     self.lidar_suspect_count = 0
    #     # return False, max(min_lidar, min_sonar)

    #     if min_lidar < SLOWDOWN_DISTANCE_FORWARD:
    #         self.lidar_suspect_count += 1
    #         if self.lidar_suspect_count >= LIDAR_FRAMES_TO_COMFIRM:
    #             fused_dist = min_lidar
    #             return True, fused_dist
    #         else:
    #             return False, min_lidar
    #     else:
    #         self.lidar_suspect_count = 0

    #     return False, min_lidar

    def fuse_lidars_and_sonars(self):
        # Sử dụng .get() với default value thay vì direct access
        # Treat 0.0 as invalid/uninitialized sonar data (use safe default instead)
        _safe = SONAR_EFFECTIVE_RANGE + 1.0
        front_up    = self.multiSonar.mapped_sonar_data.get("front_up",    _safe) or _safe
        front_left  = self.multiSonar.mapped_sonar_data.get("front_left",  _safe) or _safe
        front_right = self.multiSonar.mapped_sonar_data.get("front_right", _safe) or _safe
        
        min_sonar = np.min([front_up, front_left, front_right])
        
        self.lidar_up_nearest_object, up_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.upHorizontalLaserScanHandler)
        self.lidar_down_nearest_object, down_object_in_path_array = self.get_object_in_horizontal_lidar_range(self.downHorizontalLaserScanHandler)
        # Disabled vertical lidar - noisy, not reliable
        # self.lidar_vertical_nearest_object = self.get_object_in_vertical_lidar_range(self.verticalLaserScanHandler)
        self.lidar_vertical_nearest_object = LIDAR_MAX_RANGE
        
        # Use only horizontal lidar (vertical disabled due to noise)
        min_lidar = self.lidar_up_nearest_object

        # Fuse sonar: if any front sonar < SONAR_EFFECTIVE_RANGE, treat as obstacle immediately
        if min_sonar < SONAR_EFFECTIVE_RANGE:
            self.sonar_suspect_count += 1
            if self.sonar_suspect_count >= SONAR_FRAMES_TO_CONFIRM:
                fused_dist = min(min_sonar, min_lidar)
                self.lidar_suspect_count = 0
                return True, fused_dist
            else:
                return False, min_sonar
        else:
            self.sonar_suspect_count = 0

        if min_lidar < SLOWDOWN_DISTANCE_FORWARD:
            self.lidar_suspect_count += 1
            if self.lidar_suspect_count >= LIDAR_FRAMES_TO_COMFIRM:
                fused_dist = min_lidar
                return True, fused_dist
            else:
                return False, min_lidar
        else:
            self.lidar_suspect_count = 0

        return False, min_lidar
    
    def motion_control(self):
        self.is_obstacle, self.safety_front_nearest_object = self.fuse_lidars_and_sonars()
        _cmd_vel_linear_x = 0.0
        _cmd_vel_angular_z = 0.0
        if (self.drive_state_msg.drive_mode_state == self.drive_state_msg.JOYSTICK_MODE):
            drive_command_velocity = self.joy_velocity
            drive_command_steering = self.joy_steering_angle
        elif (self.drive_state_msg.drive_mode_state == self.drive_state_msg.AP_MODE):
            if self.motion_ctr_msg.motion == self.motion_ctr_msg.MOVING:
                drive_command_velocity = self.ai_msg.lane_follow_vel.linear.x
                drive_command_steering = self.ai_msg.lane_follow_vel.angular.z
                print("AP mode: AI velocity: ", drive_command_velocity, "AI steering: ", drive_command_steering)
            elif self.motion_ctr_msg.motion == self.motion_ctr_msg.STOP:
                drive_command_velocity = 0.0
                drive_command_steering = self.ai_msg.lane_follow_vel.angular.z
                print("STOP mode: AI velocity: ", drive_command_velocity, "AI steering: ", drive_command_steering)
            else:
                drive_command_velocity = 0.0
                drive_command_steering = 0.0
        else:
            drive_command_velocity = 0.0
            drive_command_steering = 0.0
            self.joy_velocity = 0.0
            self.joy_steering_angle = 0.0
            self.ai_msg.lane_follow_vel.linear.x = 0.0
            self.ai_msg.lane_follow_vel.angular.z = 0.0

        if drive_command_velocity >= 0:
            self.limit_forward_velocity()
            if self.safety_front_nearest_object < STOP_DISTANCE:
                self.safety_activated = True
                _cmd_vel_linear_x = 0.0
            else:
                if drive_command_velocity > self.forward_velocity_limit:
                    _cmd_vel_linear_x = self.forward_velocity_limit
                    self.safety_activated = True
                else:
                    _cmd_vel_linear_x = drive_command_velocity
                    self.safety_activated = False
        elif drive_command_velocity < 0:
            self.limit_backward_velocity()
            # Use bracket access like ROS1 - will show error if sonar mapping not working
            # Note: back sonar reads ~0.67m (ground) when clear, use lower threshold STOP_DISTANCE_BACKWARD
            if (self.multiSonar.mapped_sonar_data["back"] < STOP_DISTANCE_BACKWARD):
                self.safety_activated = True
                _cmd_vel_linear_x = 0.0
            else:
                if np.abs(drive_command_velocity) > np.abs(self.backward_velocity_limit):
                    _cmd_vel_linear_x = self.backward_velocity_limit
                    self.safety_activated = True
                else:
                    _cmd_vel_linear_x = drive_command_velocity
                    self.safety_activated = False
        _cmd_vel_angular_z = drive_command_steering
        # Ensure ROS message fields are plain Python floats (not numpy types)
        try:
            linear_x_value = float(self.pid_controller.update(_cmd_vel_linear_x, self.odom_velocity))
        except Exception:
            # Fallback: coerce via arithmetic to avoid numpy types
            linear_x_value = float(self.pid_controller.update(_cmd_vel_linear_x, self.odom_velocity) + 0.0)
        try:
            angular_z_value = float(_cmd_vel_angular_z)
        except Exception:
            angular_z_value = float(_cmd_vel_angular_z + 0.0)

        self.cmd_vel_msg.linear.x = linear_x_value
        self.cmd_vel_msg.angular.z = angular_z_value
        
        # Publish cmd_vel - Same as ROS1 architecture where safety_directly publishes
        self.cmd_vel_publisher.publish(self.cmd_vel_msg)
        
        if self.csv_file is not None and self.csv_writer is not None:
            timestamp = self.get_clock().now().nanoseconds / 1e9
            row_data = [
                timestamp,
                self.is_obstacle,
                self.safety_activated,
                self.multiSonar.mapped_sonar_data.get("front_up", 0.0),
                self.multiSonar.mapped_sonar_data.get("front_left", 0.0),
                self.multiSonar.mapped_sonar_data.get("front_right", 0.0),
                self.multiSonar.mapped_sonar_data.get("back", 0.0),
                self.lidar_up_nearest_object,
                # Removed lidar_down_nearest_object - not using this device
                self.lidar_vertical_nearest_object,
                self.safety_front_nearest_object,
                self.odom_velocity,
                self.forward_velocity_limit,
                self.backward_velocity_limit,
                self.cmd_vel_msg.linear.x
            ]
            self.csv_writer.writerow(row_data)
            self.csv_file.flush()
        self._log_print_counter += 1
        if self._log_print_counter >= 2:  # print ~25 times per second (50Hz / 2)
            self._log_print_counter = 0
            print("is_obstacle               ", self.is_obstacle)
            print("safety_activated:         ", self.safety_activated)
            print("sonar_data_front_up       ", self.multiSonar.mapped_sonar_data.get("front_up", 0.0))
            print("sonar_data_front_left     ", self.multiSonar.mapped_sonar_data.get("front_left", 0.0))
            print("sonar_data_front_right    ", self.multiSonar.mapped_sonar_data.get("front_right", 0.0))
            print("sonar_data_back           ", self.multiSonar.mapped_sonar_data.get("back", 0.0))
            print("Lidar up                  ", self.lidar_up_nearest_object)
            print("Lidar down                ", self.lidar_down_nearest_object)
            print("Lidar vertical            ", self.lidar_vertical_nearest_object)
            print("safety_front_nearest_object ", self.safety_front_nearest_object)
            print("")

    def __del__(self):
        if hasattr(self, 'csv_file') and self.csv_file is not None and not self.csv_file.closed:
            self.csv_file.close()

    def draw_plot(self):
        self.ax.cla()
        self.ax.plot(self.current_theta_origin, self.current_r_origin, 'bo', markersize=2, label='Original Data')
        if self.current_theta_in_path.size > 0:
            self.ax.plot(self.current_theta_in_path, self.current_r_in_path, 'ro', markersize=2, label='Filtered Data')
        L_section = 1.0
        theta_v = self.odom_front_wheel_angle_in_polar_coord - np.pi/2.0
        if (self.odom_velocity >= 0) & (self.odom_velocity <= MAX_SAFETY_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound =(ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        elif (self.odom_velocity >= 0) & (self.odom_velocity > MAX_SAFETY_SPEED_FORWARD) & (self.odom_velocity < MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_LEFT_BOUND_MAX - SAFETY_LEFT_BOUND_MIN) + SAFETY_LEFT_BOUND_MIN)
            safety_right_bound = (ROBOT_WIDTH/2.0) + (((self.odom_velocity - MAX_SAFETY_SPEED_FORWARD) / (MAX_SPEED_FORWARD - MAX_SAFETY_SPEED_FORWARD)) * (SAFETY_RIGHT_BOUND_MAX - SAFETY_RIGHT_BOUND_MIN) + SAFETY_RIGHT_BOUND_MIN)
        elif (self.odom_velocity >= 0) & (self.odom_velocity >= MAX_SPEED_FORWARD):
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MAX
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MAX
        else:
            safety_left_bound = (ROBOT_WIDTH/2.0) + SAFETY_LEFT_BOUND_MIN
            safety_right_bound = (ROBOT_WIDTH/2.0) + SAFETY_RIGHT_BOUND_MIN
        fixed_left = np.array([-safety_left_bound, 0])
        fixed_right = np.array([safety_right_bound, 0])
        offset = np.array([-L_section * np.sin(theta_v), L_section * np.cos(theta_v)])
        moving_left = fixed_left + offset
        moving_right = fixed_right + offset
        num_points = 10
        x_line_left = np.linspace(fixed_left[0], moving_left[0], num_points)
        y_line_left = np.linspace(fixed_left[1], moving_left[1], num_points)
        x_line_right = np.linspace(fixed_right[0], moving_right[0], num_points)
        y_line_right = np.linspace(fixed_right[1], moving_right[1], num_points)
        r_line_left = np.sqrt(x_line_left**2 + y_line_left**2)
        theta_line_left = np.arctan2(y_line_left, x_line_left)
        r_line_right = np.sqrt(x_line_right**2 + y_line_right**2)
        theta_line_right = np.arctan2(y_line_right, x_line_right)
        self.ax.plot(theta_line_left, r_line_left, 'g-', linewidth=2, label='Left Wheel')
        self.ax.plot(theta_line_right, r_line_right, 'g-', linewidth=2, label='Right Wheel')
        self.ax.set_title("Polar Plot: front_wheel_angle = {:.2f} rad".format(self.odom_front_wheel_angle_in_polar_coord))
        self.ax.legend()
        self.fig.canvas.draw()
        print("Plot")

class PIDController:
    def __init__(self, kp, ki, kd, dt=0.02, command_limits=(-1, 5.6), direction_threshold=0.1):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.integral = 0.0
        self.previous_error = 0.0
        self.command_limits = command_limits
        self.direction_threshold = direction_threshold

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0

    def clamp(self, value, lower, upper):
        if lower is not None:
            value = max(lower, value)
        if upper is not None:
            value = min(upper, value)
        return value

    def update(self, setpoint, feedback):
        error = setpoint - feedback
        P = self.kp * error
        self.integral += error * self.dt
        I = self.ki * self.integral
        D = self.kd * ((error - self.previous_error) / self.dt)
        self.previous_error = error
        control_effort = P + I + D
        command_velocity = setpoint + control_effort
        command_velocity = self.clamp(command_velocity, self.command_limits[0], self.command_limits[1])
        if feedback > self.direction_threshold and command_velocity < 0:
            command_velocity = 0
        elif feedback < -self.direction_threshold and command_velocity > 0:
            command_velocity = 0
        return command_velocity

def main(args=None):
    rclpy.init(args=args)
    safety_and_motion_control = SafetyAndMotionControl()
    
    try:
        rclpy.spin(safety_and_motion_control)
    except KeyboardInterrupt:
        pass
    finally:
        safety_and_motion_control.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 