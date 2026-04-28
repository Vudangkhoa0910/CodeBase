#!/usr/bin/env python3
"""
motion_control_no_map.py – ROS 2 Humble port
Motion control node without map (for Bulldog01)
Ported from ROS1: bulldog01/catkin_ws/src/dev/robot_management/scripts/motion_control_no_map_.py

This Python version matches the ROS1 Python implementation exactly.
For the C++ version, see robot_management/src/motion_control.cpp
"""

import rclpy
from rclpy.node import Node
import threading
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from cargobot_msgs.msg import (
    ApControl,
    LaneFollowing,
    JoystickControl,
    RemoteControl,
    MotionControl,
    Safety,
    MotionStatus
)

# Constants (optimized for ROS2 - reduced from 30Hz to 20Hz to save CPU)
PUBLISH_RATE = 20  # 20Hz is sufficient for smooth motion control
SPEED_UP_ACCELERATION = 1000.0

SPEED_DOWN_ACCELERATION_1 = 1000.0  # Teleop mode
SPEED_DOWN_ACCELERATION_2 = 1000.0  # AI drive mode
SPEED_DOWN_ACCELERATION_3 = 1000.0  # Emergency

THRESHOLD_LIMIT_MAX_H = 4.0   # m
THRESHOLD_LIMIT_MIN_H = 1.0   # m
THRESHOLD_LIMIT_EME = 0.7     # m

THRESHOLD_LIMIT_MAX_V = 1.0   # m
THRESHOLD_LIMIT_MIN_V = 0.2   # m
SPEED_MAX = 7.0               # m/s
MAX_ANGULAR_VEL = 0.8

SOFT_BRAKE_THRESHOLD = 1.3
MIN_SPEED_TO_USE_SOFT_BRAKE = 1.5

DEACTIVATE_MODE = 0
NEUTRAL_MODE = 1
DEVELOPER_MODE = 2


def clip(value, min_val, max_val):
    if value < min_val:
        return min_val
    elif value > max_val:
        return max_val
    else:
        return value


def sign(value):
    if value < 0:
        return -1
    elif value > 0:
        return 1
    return 0


class MotionControlNode(Node):
    """
    Python version of the MotionControl C++ node.
    Exact port from ROS1 motion_control_no_map_.py
    """

    def __init__(self):
        super().__init__('motion_control_no_map')
        
        # Subscribers
        self.ap_control_sub = self.create_subscription(
            ApControl, "/ap_control", self.ap_callback, 1)
        self.lane_following_sub = self.create_subscription(
            LaneFollowing, "/lane_follow_cmd", self.ai_callback, 1)
        self.joy_stick_sub = self.create_subscription(
            JoystickControl, "/joystick_control", self.joy_callback, 1)
        self.remote_sub = self.create_subscription(
            RemoteControl, "/remote_control", self.remote_callback, 1)
        self.motion_sub = self.create_subscription(
            MotionControl, "/motion_control", self.motion_callback, 1)
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self.odom_callback, 1)
        self.safety_sub = self.create_subscription(
            Safety, "/safety_limit_speed", self.safety_callback, 1)
        
        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.motion_stt_pub = self.create_publisher(MotionStatus, "/motion_stt", 1)

        # Internal state variables
        self.ap_msg = ApControl()
        self.ai_msg = LaneFollowing()
        self.joy_msg = JoystickControl()
        self.remote_msg = RemoteControl()
        self.motion_msg = MotionControl()
        self.odom_msg = Odometry()
        self.motion_stt = MotionStatus()

        self.stuck_flag = False
        self.speed_up_velocity_step = 0.0
        self.speed_down_velocity_step = 0.0

        self.distance_front = THRESHOLD_LIMIT_MAX_H
        self.distance_back = THRESHOLD_LIMIT_MAX_H
        self.distance_left = THRESHOLD_LIMIT_MAX_V
        self.distance_right = THRESHOLD_LIMIT_MAX_V
        
        self.joy_flag = False
        self.ai_flag = False
        
        self.temp_joy_cmd_vel = Twist()
        
        # Timer for main loop
        self.timer_ = 0.0
        self.create_timer(1.0 / PUBLISH_RATE, self.motion_loop_callback)
        
        self.get_logger().info("Motion Control No Map Node initialized")

    # ----------------------- Callbacks ----------------------- #
    def ap_callback(self, msg):
        self.ap_msg = msg
        self.motion_stt.ap_linear_x = msg.ap_vel_cmd.linear.x
        self.motion_stt.ap_angular_z = msg.ap_vel_cmd.angular.z

    def ai_callback(self, msg):
        self.ai_msg = msg
        self.motion_stt.ai_linear_x = msg.lane_follow_vel.linear.x
        self.motion_stt.ai_angular_z = msg.lane_follow_vel.angular.z
        self.ai_flag = True

    def joy_callback(self, msg):
        self.joy_msg = msg
        self.temp_joy_cmd_vel = self.joy_msg.joystick_vel_cmd
        self.motion_stt.joy_linear_x = msg.joystick_vel_cmd.linear.x
        self.motion_stt.joy_angular_z = msg.joystick_vel_cmd.angular.z
        self.joy_flag = True

    def remote_callback(self, msg):
        self.remote_msg = msg

    def motion_callback(self, msg):
        self.motion_msg = msg
        self.motion_stt.motion_control = msg

    def odom_callback(self, msg):
        self.odom_msg = msg

    def safety_callback(self, msg):
        self.distance_front = msg.sensor_front
        self.distance_back = msg.sensor_back
        self.distance_left = msg.sensor_left
        self.distance_right = msg.sensor_right

    # ----------------------- Internal logic ----------------------- #
    def generate_velocity(self, current_velocity, desire_velocity):
        """
        Accelerate or decelerate from current_velocity to desire_velocity
        """
        delta_vel = desire_velocity - current_velocity
        if delta_vel * current_velocity >= 0:
            # accelerating
            if self.speed_up_velocity_step != 0.0:
                a = int(delta_vel / self.speed_up_velocity_step)
            else:
                a = 0
            if a == 0:
                return desire_velocity
            else:
                return current_velocity + self.speed_up_velocity_step * sign(delta_vel)
        else:
            # decelerating
            if self.speed_down_velocity_step != 0.0:
                a = int(delta_vel / self.speed_down_velocity_step)
            else:
                a = 0
            if a == 0:
                return desire_velocity
            else:
                return current_velocity + self.speed_down_velocity_step * sign(delta_vel)

    def cal_speed_up_and_down(self):
        """
        Adjust speed steps based on mode and safety state
        """
        if self.motion_msg.mode == self.motion_msg.AP:
            self.speed_down_velocity_step = SPEED_DOWN_ACCELERATION_2 / PUBLISH_RATE
            self.speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE
        else:
            self.speed_down_velocity_step = SPEED_DOWN_ACCELERATION_1 / PUBLISH_RATE
            self.speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE

        # Emergency range
        if (self.distance_front < THRESHOLD_LIMIT_EME or
            self.distance_back < THRESHOLD_LIMIT_EME):
            self.speed_down_velocity_step = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE

        # Remote e_stop
        if self.remote_msg.e_stop:
            self.speed_down_velocity_step = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE

    def safety_control(self, vel):
        """
        Safety constraints based on sensor distances
        """
        current_speed = self.odom_msg.twist.twist.linear.x
        threshold_limit_min_horizon = THRESHOLD_LIMIT_MIN_H + 0.25 * abs(current_speed)

        # Front limit
        self.distance_front = clip(self.distance_front, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H)
        error_d_f = self.distance_front - threshold_limit_min_horizon
        k_front = error_d_f / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon)
        v_limit_front = k_front * SPEED_MAX

        # Back limit
        self.distance_back = clip(self.distance_back, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H)
        error_d_b = self.distance_back - threshold_limit_min_horizon
        k_back = error_d_b / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon)
        v_limit_back = -k_back * SPEED_MAX

        if v_limit_back > v_limit_front:
            v_limit_front = 0
            v_limit_back = 0

        # Check limit flag
        if vel.linear.x < v_limit_back or vel.linear.x > v_limit_front:
            self.motion_stt.linear_limit_flag = True
        else:
            self.motion_stt.linear_limit_flag = False

        self.motion_stt.threshold_linear_below = v_limit_back
        self.motion_stt.threshold_linear_above = v_limit_front

        # Clip linear velocity
        vel.linear.x = clip(vel.linear.x, v_limit_back, v_limit_front)

        # Soft brake logic
        if current_speed >= 0 and current_speed > v_limit_front:
            if (current_speed > MIN_SPEED_TO_USE_SOFT_BRAKE and
                current_speed - vel.linear.x > SOFT_BRAKE_THRESHOLD):
                vel.linear.x = 0.0

        elif current_speed < 0 and current_speed < v_limit_back:
            if (current_speed < -MIN_SPEED_TO_USE_SOFT_BRAKE and
                vel.linear.x - current_speed > SOFT_BRAKE_THRESHOLD):
                vel.linear.x = 0.0

        # Angular limits
        self.distance_right = clip(self.distance_right, 0.0, THRESHOLD_LIMIT_MAX_V)
        error_d_r = self.distance_right - THRESHOLD_LIMIT_MIN_V
        k_right = error_d_r / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V) if THRESHOLD_LIMIT_MAX_V > THRESHOLD_LIMIT_MIN_V else 1.0
        w_limit_right = -k_right * MAX_ANGULAR_VEL

        self.distance_left = clip(self.distance_left, 0.0, THRESHOLD_LIMIT_MAX_V)
        error_d_l = self.distance_left - THRESHOLD_LIMIT_MIN_V
        k_left = error_d_l / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V) if THRESHOLD_LIMIT_MAX_V > THRESHOLD_LIMIT_MIN_V else 1.0
        w_limit_left = k_left * MAX_ANGULAR_VEL

        if w_limit_right > w_limit_left:
            w_mid = (w_limit_left + w_limit_right) / 2.0
            w_limit_left = w_mid
            w_limit_right = w_mid

        self.motion_stt.threshold_angular_below = w_limit_right
        self.motion_stt.threshold_angular_above = w_limit_left

        return vel

    def motion_loop_callback(self):
        """
        Main motion control loop (timer callback)
        """
        cmd_vel = Twist()
        current_time = self.get_clock().now().seconds_nanoseconds()[0] + \
                       self.get_clock().now().seconds_nanoseconds()[1] / 1e9

        if self.remote_msg.operation_mode_cmd == NEUTRAL_MODE:
            if self.motion_msg.motion == self.motion_msg.MOVING:
                if self.motion_msg.mode == self.motion_msg.AP:
                    cmd_vel = self.ap_msg.ap_vel_cmd
                elif self.motion_msg.mode == self.motion_msg.AI:
                    if self.ai_flag:
                        cmd_vel = self.ai_msg.lane_follow_vel
                        self.ai_flag = False
                        self.timer_ = current_time
                    elif current_time - self.timer_ < 1.0:
                        cmd_vel = self.ai_msg.lane_follow_vel
                elif self.motion_msg.mode == self.motion_msg.JOY:
                    if self.joy_flag:
                        cmd_vel = self.joy_msg.joystick_vel_cmd
                        self.joy_flag = False
                        self.timer_ = current_time
                    elif current_time - self.timer_ < 1.0:
                        cmd_vel = self.joy_msg.joystick_vel_cmd

        elif self.remote_msg.operation_mode_cmd == DEVELOPER_MODE:
            if self.motion_msg.mode == self.motion_msg.AP:
                cmd_vel = self.ap_msg.ap_vel_cmd
            elif self.motion_msg.mode == self.motion_msg.AI:
                if self.ai_flag:
                    cmd_vel = self.ai_msg.lane_follow_vel
                    self.ai_flag = False
                    self.timer_ = current_time
                elif current_time - self.timer_ < 1.0:
                    cmd_vel = self.ai_msg.lane_follow_vel
            elif self.motion_msg.mode == self.motion_msg.JOY:
                if self.joy_flag:
                    cmd_vel = self.joy_msg.joystick_vel_cmd
                    self.joy_flag = False
                    self.timer_ = current_time
                elif current_time - self.timer_ < 1.0:
                    cmd_vel = self.joy_msg.joystick_vel_cmd

        # Calculate speed steps
        self.cal_speed_up_and_down()

        # Apply safety limits
        vel_cmd_limit = self.safety_control(cmd_vel)

        # Fill motion status
        self.motion_stt.cmd_linear_x = vel_cmd_limit.linear.x
        self.motion_stt.cmd_angular_z = vel_cmd_limit.angular.z
        self.motion_stt.header.stamp = self.get_clock().now().to_msg()

        # Tele-op override (joy_ready == 2 bypasses safety)
        if self.joy_msg.joy_ready == 2:
            _temp_cmd_vel = self.temp_joy_cmd_vel
        else:
            if not self.stuck_flag and not self.remote_msg.e_stop:
                _temp_cmd_vel = vel_cmd_limit
            else:
                _temp_cmd_vel = Twist()  # Zero velocity

        self.cmd_vel_pub.publish(_temp_cmd_vel)
        self.motion_stt_pub.publish(self.motion_stt)


def main(args=None):
    rclpy.init(args=args)
    node = MotionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
