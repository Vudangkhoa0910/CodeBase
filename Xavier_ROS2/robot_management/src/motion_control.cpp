/**
 * Motion Control Node for Bulldog01 - ROS2
 * 
 * Port chính xác từ ROS1 bulldog01/catkin_ws/src/dev/robot_management/src/motion_control.cpp
 * 
 * Features:
 * - Multi-mode control (AP, AI, JOY)
 * - Safety speed limiting
 * - Wheel drive mode switching (AWD/RWD)
 * - Soft brake functionality
 * - E-stop handling
 */

#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <iostream>
#include <algorithm>
#include <vector>
#include <cmath>
#include <std_msgs/msg/u_int8.hpp>
#include <cargobot_msgs/msg/motion_control.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cargobot_msgs/msg/ap_control.hpp>
#include <cargobot_msgs/msg/lane_following.hpp>
#include <cargobot_msgs/msg/joystick_control.hpp>
#include <cargobot_msgs/msg/safety.hpp>
#include <cargobot_msgs/msg/remote_control.hpp>
#include <cargobot_msgs/msg/motion_status.hpp>

using namespace std;

// ============================================================================
// Constants - Match ROS1 bulldog01 exactly
// ============================================================================
#define PUBLISH_RATE 30
#define SPEED_UP_ACCELERATION 1000.0       // Same as ROS1
#define SPEED_DOWN_ACCELERATION_1 1000.0   // m/(s^2) in tele-ope mode
#define SPEED_DOWN_ACCELERATION_2 1000.0   // m/(s^2) in AI drive mode
#define SPEED_DOWN_ACCELERATION_3 1000.0   // m/(s^2) in EME

#define THRESHOLD_LIMIT_MAX_H  4.0f  // m
#define THRESHOLD_LIMIT_MIN_H  1.0f
#define THRESHOLD_LIMIT_EME  0.7f
#define THRESHOLD_LIMIT_MAX_V  1.0f  // m
#define THRESHOLD_LIMIT_MIN_V  0.2f 
#define SPEED_MAX 7.0f               // Same as ROS1 bulldog01
#define MAX_ANGULAR_VEL 0.8f

// Soft brake thresholds - from ROS1 bulldog01
#define SOFT_BRAKE_THRESHOLD 1.3f
#define MIN_SPEED_TO_USE_SOFT_BRAKE 1.5f

// Bypass mode for joystick
#define BYPASS 2

// Wheel drive mode thresholds - from ROS1 bulldog01
#define AWD_VEL_THRESHOLD 0.8f       // AWD if velocity < 0.8 m/s
#define RWD_VEL_THRESHOLD 0.9f       // RWD if velocity > 0.9 m/s
#define WHEEL_DRIVE_TIME_THRESHOLD 1.0  // 1 second

// ============================================================================
// Helper functions
// ============================================================================
template<class T>
T clip(T value, T min, T max)
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

template<class T>
T sign(T value)
{
    if (value < 0) return -1;
    if (value > 0) return 1;
    return value;
}

// ============================================================================
// Motion Control Class
// ============================================================================
class MotionControl : public rclcpp::Node
{
public:
    // Subscriptions
    rclcpp::Subscription<cargobot_msgs::msg::ApControl>::SharedPtr ap_control_sub;
    rclcpp::Subscription<cargobot_msgs::msg::LaneFollowing>::SharedPtr lane_following_sub;
    rclcpp::Subscription<cargobot_msgs::msg::JoystickControl>::SharedPtr joy_stick_sub;
    rclcpp::Subscription<cargobot_msgs::msg::RemoteControl>::SharedPtr remote_sub;
    rclcpp::Subscription<cargobot_msgs::msg::MotionControl>::SharedPtr motion_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    rclcpp::Subscription<cargobot_msgs::msg::Safety>::SharedPtr safety_sub;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;
    rclcpp::Publisher<cargobot_msgs::msg::MotionStatus>::SharedPtr motion_stt_pub;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr wheel_drive_pub;  // NEW: wheel drive mode

    // Messages
    cargobot_msgs::msg::ApControl ap_msg;
    cargobot_msgs::msg::LaneFollowing ai_msg;
    cargobot_msgs::msg::JoystickControl joy_msg;
    cargobot_msgs::msg::RemoteControl remote_msg;
    cargobot_msgs::msg::MotionControl motion_msg;
    nav_msgs::msg::Odometry odom_msg;
    geometry_msgs::msg::Twist cmd_vel;
    geometry_msgs::msg::Twist cmd_vel_zero;
    cargobot_msgs::msg::MotionStatus motion_stt;
    std_msgs::msg::UInt8 wheel_drive_msg;

    // State variables
    bool stuck_flag = false;
    float speed_up_velocity_step, speed_up_as_equal, speed_down_velocity_step, speed_down_as_equal;
    float distance_front = THRESHOLD_LIMIT_MAX_H;
    float distance_back = THRESHOLD_LIMIT_MAX_H;
    float distance_left = THRESHOLD_LIMIT_MAX_V;
    float distance_right = THRESHOLD_LIMIT_MAX_V;
    bool joy_flag = false;
    bool ai_flag = false;

    // Wheel drive mode state - NEW from ROS1 bulldog01
    uint8_t current_wheel_drive_mode = 0;  // 0: RWD, 255: AWD
    double low_speed_start_time = 0.0;
    double high_speed_start_time = 0.0;
    bool switch_to_awd = false;
    bool switch_to_rwd = false;

    // Timer
    rclcpp::TimerBase::SharedPtr motion_timer_;
    double timer_ = 0.0;

    MotionControl() : Node("motion_control")
    {
        // Subscriptions
        ap_control_sub = this->create_subscription<cargobot_msgs::msg::ApControl>(
            "/ap_control", 1, std::bind(&MotionControl::apCallback, this, std::placeholders::_1));
        lane_following_sub = this->create_subscription<cargobot_msgs::msg::LaneFollowing>(
            "/lane_follow_cmd", 1, std::bind(&MotionControl::aiCallback, this, std::placeholders::_1));
        joy_stick_sub = this->create_subscription<cargobot_msgs::msg::JoystickControl>(
            "/joystick_control", 1, std::bind(&MotionControl::joyCallback, this, std::placeholders::_1));
        remote_sub = this->create_subscription<cargobot_msgs::msg::RemoteControl>(
            "/remote_control", 1, std::bind(&MotionControl::remoteCallback, this, std::placeholders::_1));
        motion_sub = this->create_subscription<cargobot_msgs::msg::MotionControl>(
            "/motion_control", 1, std::bind(&MotionControl::motionCallback, this, std::placeholders::_1));
        odom_sub = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 1, std::bind(&MotionControl::odomCallback, this, std::placeholders::_1));
        safety_sub = this->create_subscription<cargobot_msgs::msg::Safety>(
            "/safety_limit_speed", 1, std::bind(&MotionControl::safetyCallback, this, std::placeholders::_1));

        // Publishers
        cmd_vel_pub = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
        motion_stt_pub = this->create_publisher<cargobot_msgs::msg::MotionStatus>("/motion_stt", 1);
        wheel_drive_pub = this->create_publisher<std_msgs::msg::UInt8>("/wheel_drive_mode", 1);  // NEW

        // Initialize wheel drive mode to RWD
        wheel_drive_msg.data = 0;

        // Timer for motion loop
        motion_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / PUBLISH_RATE),
            std::bind(&MotionControl::motion, this));

        RCLCPP_INFO(this->get_logger(), "Motion Control Node started (Bulldog01 ROS2)");
    }

    // ========================================================================
    // Callbacks
    // ========================================================================
    void apCallback(const cargobot_msgs::msg::ApControl::SharedPtr msg)
    {
        ap_msg = *msg;
        motion_stt.ap_linear_x = msg->ap_vel_cmd.linear.x;
        motion_stt.ap_angular_z = msg->ap_vel_cmd.angular.z;
    }

    void aiCallback(const cargobot_msgs::msg::LaneFollowing::SharedPtr msg)
    {
        ai_msg = *msg;
        motion_stt.ai_linear_x = msg->lane_follow_vel.linear.x;
        motion_stt.ai_angular_z = msg->lane_follow_vel.angular.z;
        ai_flag = true;
    }

    void joyCallback(const cargobot_msgs::msg::JoystickControl::SharedPtr msg)
    {
        joy_msg = *msg;
        motion_stt.joy_linear_x = msg->joystick_vel_cmd.linear.x;
        motion_stt.joy_angular_z = msg->joystick_vel_cmd.angular.z;
        joy_flag = true;
    }

    void remoteCallback(const cargobot_msgs::msg::RemoteControl::SharedPtr msg)
    {
        remote_msg = *msg;
    }

    void motionCallback(const cargobot_msgs::msg::MotionControl::SharedPtr msg)
    {
        motion_msg = *msg;
        motion_stt.motion_control = *msg;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_msg = *msg;
        
        // Wheel drive mode switching logic - from ROS1 bulldog01
        float current_speed = fabs(msg->twist.twist.linear.x);
        double current_time = this->now().seconds();

        if (current_speed < AWD_VEL_THRESHOLD)
        {
            if (low_speed_start_time == 0.0)
                low_speed_start_time = current_time;
            if (current_time - low_speed_start_time > WHEEL_DRIVE_TIME_THRESHOLD)
                switch_to_awd = true;
            high_speed_start_time = 0.0;
        }
        else if (current_speed > RWD_VEL_THRESHOLD)
        {
            if (high_speed_start_time == 0.0)
                high_speed_start_time = current_time;
            if (current_time - high_speed_start_time > WHEEL_DRIVE_TIME_THRESHOLD)
                switch_to_rwd = true;
            low_speed_start_time = 0.0;
        }
        else
        {
            low_speed_start_time = 0.0;
            high_speed_start_time = 0.0;
        }
    }

    void safetyCallback(const cargobot_msgs::msg::Safety::SharedPtr msg)
    {
        distance_front = msg->sensor_front;
        distance_back = msg->sensor_back;
        distance_left = msg->sensor_left;
        distance_right = msg->sensor_right;
    }

    // ========================================================================
    // Velocity generation
    // ========================================================================
    float generateVelocity(float current_velocity, float desire_velocity)
    {
        float _set_velocity;        
        float delta_vel = desire_velocity - current_velocity;
        if (delta_vel * current_velocity >= 0)
        {
            int a = (int)(delta_vel / speed_up_velocity_step);
            if (a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_up_velocity_step * sign(delta_vel);
        }
        else
        {
            int a = (int)(delta_vel / speed_down_velocity_step);
            if (a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_down_velocity_step * sign(delta_vel);
        }
        return _set_velocity;
    }

    void cal_speed_up_and_down()
    {
        if (motion_msg.mode == motion_msg.AP)
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_2 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        else
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_1 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        if (distance_front < THRESHOLD_LIMIT_EME || distance_back < THRESHOLD_LIMIT_EME)
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        if (remote_msg.e_stop) 
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE;
    }

    // ========================================================================
    // Safety control with soft brake - from ROS1 bulldog01
    // ========================================================================
    geometry_msgs::msg::Twist safety_control(geometry_msgs::msg::Twist vel)
    {
        float current_speed = odom_msg.twist.twist.linear.x;
        float threshold_limit_min_horizon = THRESHOLD_LIMIT_MIN_H + (float)(0.25 * abs(current_speed));
        
        distance_front = clip(distance_front, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H);
        float error_d_f = distance_front - threshold_limit_min_horizon;
        float k_front = error_d_f / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon);
        float v_limit_front = k_front * SPEED_MAX;

        distance_back = clip(distance_back, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H);
        float error_d_b = distance_back - threshold_limit_min_horizon;
        float k_back = error_d_b / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon);
        float v_limit_back = -k_back * SPEED_MAX;
        
        if (v_limit_back > v_limit_front)
        {
            v_limit_front = 0;
            v_limit_back = 0;
        }
        
        if (vel.linear.x < v_limit_back || vel.linear.x > v_limit_front) 
            motion_stt.linear_limit_flag = true;
        else 
            motion_stt.linear_limit_flag = false;

        motion_stt.threshold_linear_below = v_limit_back;
        motion_stt.threshold_linear_above = v_limit_front;

        vel.linear.x = clip(vel.linear.x, (double)v_limit_back, (double)v_limit_front);
        
        // Soft brake logic - from ROS1 bulldog01
        if (current_speed >= 0 && current_speed > v_limit_front)
        {
            if (current_speed > MIN_SPEED_TO_USE_SOFT_BRAKE &&
                current_speed - vel.linear.x > SOFT_BRAKE_THRESHOLD)
            {
                vel.linear.x = 0;
            }
        }
        else if (current_speed < 0 && current_speed < v_limit_back)
        {
            if (current_speed < -MIN_SPEED_TO_USE_SOFT_BRAKE &&
                vel.linear.x - current_speed > SOFT_BRAKE_THRESHOLD)
            {
                vel.linear.x = 0;
            }
        }

        // Angular velocity limits
        distance_right = clip(distance_right, 0.0f, THRESHOLD_LIMIT_MAX_V);
        float error_d_r = distance_right - THRESHOLD_LIMIT_MIN_V;
        float k_right = error_d_r / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V);
        double w_limit_right = -k_right * MAX_ANGULAR_VEL;

        distance_left = clip(distance_left, 0.0f, THRESHOLD_LIMIT_MAX_V);
        float error_d_l = distance_left - THRESHOLD_LIMIT_MIN_V;
        float k_left = error_d_l / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V);
        double w_limit_left = k_left * MAX_ANGULAR_VEL;

        if (w_limit_right > w_limit_left)
        {
            w_limit_left = (w_limit_left + w_limit_right) / 2;
            w_limit_right = w_limit_left;
        }

        motion_stt.threshold_angular_below = w_limit_right;
        motion_stt.threshold_angular_above = w_limit_left;
        
        return vel;
    }

    // ========================================================================
    // Main motion loop
    // ========================================================================
    void motion()
    {
        cmd_vel = geometry_msgs::msg::Twist();
        cmd_vel_zero = geometry_msgs::msg::Twist();

        if (motion_msg.motion == motion_msg.MOVING)
        {
            switch (motion_msg.mode)
            {
            case motion_msg.AP:
                cmd_vel = ap_msg.ap_vel_cmd;
                break;
            case motion_msg.AI:
                if (ai_flag) 
                {
                    cmd_vel = ai_msg.lane_follow_vel;
                    ai_flag = false;
                    timer_ = this->now().seconds();
                }
                else if (this->now().seconds() - timer_ < 1.0)
                {
                    cmd_vel = ai_msg.lane_follow_vel;
                }
                break;
            case motion_msg.JOY:
                if (joy_flag)
                {
                    cmd_vel = joy_msg.joystick_vel_cmd;
                    timer_ = this->now().seconds();
                }
                else if (this->now().seconds() - timer_ < 1.0)  // Extended to 1s for network jitter
                {
                    cmd_vel = joy_msg.joystick_vel_cmd;
                }
                break;
            default:
                break;
            }
        }

        cal_speed_up_and_down();
        auto vel_cmd_limit = safety_control(cmd_vel);
        
        // BYPASS mode for joystick - from ROS1 bulldog01
        if (joy_msg.joy_ready == BYPASS)
        {
            if (joy_flag)
            {
                cmd_vel_pub->publish(joy_msg.joystick_vel_cmd);
            }
            else if (this->now().seconds() - timer_ > 1.0)  // Match timeout above
            {
                cmd_vel_pub->publish(cmd_vel_zero);
            }
        }
        else
        {
            if (!stuck_flag && !remote_msg.e_stop) 
                cmd_vel_pub->publish(vel_cmd_limit);
        }

        // Wheel drive mode switching - from ROS1 bulldog01
        if (switch_to_awd && current_wheel_drive_mode != 255)
        {
            wheel_drive_msg.data = 255;  // AWD
            wheel_drive_pub->publish(wheel_drive_msg);
            current_wheel_drive_mode = 255;
            RCLCPP_INFO(this->get_logger(), "Switched to AWD");
            switch_to_awd = false;
        }
        else if (switch_to_rwd && current_wheel_drive_mode != 0)
        {
            wheel_drive_msg.data = 0;  // RWD
            wheel_drive_pub->publish(wheel_drive_msg);
            current_wheel_drive_mode = 0;
            RCLCPP_INFO(this->get_logger(), "Switched to RWD");
            switch_to_rwd = false;
        }

        joy_flag = false;

        // Publish motion status
        motion_stt.cmd_linear_x = vel_cmd_limit.linear.x;
        motion_stt.cmd_angular_z = vel_cmd_limit.angular.z;
        motion_stt.header.stamp = this->now();
        motion_stt_pub->publish(motion_stt);
    }
};

// ============================================================================
// Main
// ============================================================================
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotionControl>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
