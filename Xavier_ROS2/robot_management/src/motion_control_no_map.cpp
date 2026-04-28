/**
 * motion_control_no_map.cpp - ROS2 Humble port
 * Motion Control without map for Bulldog01
 * Ported from ROS1: robot_management/src/motion_control_no_map.cpp
 */

#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <iostream>
#include <algorithm>
#include <vector>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cargobot_msgs/msg/motion_control.hpp>
#include <cargobot_msgs/msg/ap_control.hpp>
#include <cargobot_msgs/msg/lane_following.hpp>
#include <cargobot_msgs/msg/joystick_control.hpp>
#include <cargobot_msgs/msg/safety.hpp>
#include <cargobot_msgs/msg/remote_control.hpp>
#include <cargobot_msgs/msg/motion_status.hpp>

#define PUBLISH_RATE 30
#define SPEED_UP_ACCELERATION 1000.0

#define SPEED_DOWN_ACCELERATION_1 1000.0  // m/(s^2) in tele-ope mode
#define SPEED_DOWN_ACCELERATION_2 1000.0  // m/(s^2) in AI drive mode
#define SPEED_DOWN_ACCELERATION_3 1000.0  // m/(s^2) in EME

#define THRESHOLD_LIMIT_MAX_H  4.0f  // m
#define THRESHOLD_LIMIT_MIN_H  1.0f

#define THRESHOLD_LIMIT_EME  0.7f

#define THRESHOLD_LIMIT_MAX_V  1.0f  // m
#define THRESHOLD_LIMIT_MIN_V  0.2f
#define SPEED_MAX 7.0f

#define MAX_ANGULAR_VEL 0.8f

#define SOFT_BRAKE_THRESHOLD 1.3f
#define MIN_SPEED_TO_USE_SOFT_BRAKE 1.5f

#define DEACTIVATE_MODE 0
#define NEUTRAL_MODE 1
#define DEVELOPER_MODE 2

template<class T>
T clip(T value, T min, T max) {
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

template<class T>
T sign(T value) {
    if (value < 0) return -1;
    if (value > 0) return 1;
    return value;
}

class MotionControlNoMap : public rclcpp::Node {
public:
    MotionControlNoMap() : Node("motion_control_no_map") {
        // Subscribers
        ap_control_sub_ = this->create_subscription<cargobot_msgs::msg::ApControl>(
            "/ap_control", 1, std::bind(&MotionControlNoMap::apCallback, this, std::placeholders::_1));
        lane_following_sub_ = this->create_subscription<cargobot_msgs::msg::LaneFollowing>(
            "/lane_follow_cmd", 1, std::bind(&MotionControlNoMap::aiCallback, this, std::placeholders::_1));
        joy_stick_sub_ = this->create_subscription<cargobot_msgs::msg::JoystickControl>(
            "/joystick_control", 1, std::bind(&MotionControlNoMap::joyCallback, this, std::placeholders::_1));
        remote_sub_ = this->create_subscription<cargobot_msgs::msg::RemoteControl>(
            "/remote_control", 1, std::bind(&MotionControlNoMap::remoteCallback, this, std::placeholders::_1));
        motion_sub_ = this->create_subscription<cargobot_msgs::msg::MotionControl>(
            "/motion_control", 1, std::bind(&MotionControlNoMap::motionCallback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 1, std::bind(&MotionControlNoMap::odomCallback, this, std::placeholders::_1));
        safety_sub_ = this->create_subscription<cargobot_msgs::msg::Safety>(
            "/safety_limit_speed", 1, std::bind(&MotionControlNoMap::safetyCallback, this, std::placeholders::_1));

        // Publishers
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
        motion_stt_pub_ = this->create_publisher<cargobot_msgs::msg::MotionStatus>("/motion_stt", 1);

        // Timer for main control loop
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / PUBLISH_RATE),
            std::bind(&MotionControlNoMap::motionLoop, this));

        RCLCPP_INFO(this->get_logger(), "Motion Control No Map initialized");
    }

private:
    // Subscribers
    rclcpp::Subscription<cargobot_msgs::msg::ApControl>::SharedPtr ap_control_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::LaneFollowing>::SharedPtr lane_following_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::JoystickControl>::SharedPtr joy_stick_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::RemoteControl>::SharedPtr remote_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::MotionControl>::SharedPtr motion_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::Safety>::SharedPtr safety_sub_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<cargobot_msgs::msg::MotionStatus>::SharedPtr motion_stt_pub_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    // Messages
    cargobot_msgs::msg::ApControl ap_msg_;
    cargobot_msgs::msg::LaneFollowing ai_msg_;
    cargobot_msgs::msg::JoystickControl joy_msg_;
    cargobot_msgs::msg::RemoteControl remote_msg_;
    cargobot_msgs::msg::MotionControl motion_msg_;
    nav_msgs::msg::Odometry odom_msg_;
    geometry_msgs::msg::Twist cmd_vel_;
    cargobot_msgs::msg::MotionStatus motion_stt_;

    // State variables
    bool stuck_flag_ = false;
    float speed_up_velocity_step_ = 0.0f;
    float speed_down_velocity_step_ = 0.0f;
    float distance_front_ = THRESHOLD_LIMIT_MAX_H;
    float distance_back_ = THRESHOLD_LIMIT_MAX_H;
    float distance_left_ = THRESHOLD_LIMIT_MAX_V;
    float distance_right_ = THRESHOLD_LIMIT_MAX_V;
    bool joy_flag_ = false;
    bool ai_flag_ = false;
    int pre_operation_mode_ = NEUTRAL_MODE;
    int operation_mode_ = NEUTRAL_MODE;
    double ai_timer_ = 0.0;
    double joy_timer_ = 0.0;

    void apCallback(const cargobot_msgs::msg::ApControl::SharedPtr msg) {
        ap_msg_ = *msg;
        motion_stt_.ap_linear_x = msg->ap_vel_cmd.linear.x;
        motion_stt_.ap_angular_z = msg->ap_vel_cmd.angular.z;
    }

    void aiCallback(const cargobot_msgs::msg::LaneFollowing::SharedPtr msg) {
        ai_msg_ = *msg;
        motion_stt_.ai_linear_x = msg->lane_follow_vel.linear.x;
        motion_stt_.ai_angular_z = msg->lane_follow_vel.angular.z;
        ai_flag_ = true;
    }

    void joyCallback(const cargobot_msgs::msg::JoystickControl::SharedPtr msg) {
        joy_msg_ = *msg;
        motion_stt_.joy_linear_x = msg->joystick_vel_cmd.linear.x;
        motion_stt_.joy_angular_z = msg->joystick_vel_cmd.angular.z;
        joy_flag_ = true;
    }

    void remoteCallback(const cargobot_msgs::msg::RemoteControl::SharedPtr msg) {
        remote_msg_ = *msg;
        if (remote_msg_.operation_mode_cmd == DEACTIVATE_MODE) {
            operation_mode_ = DEACTIVATE_MODE;
        } else if (remote_msg_.operation_mode_cmd == DEVELOPER_MODE) {
            operation_mode_ = DEVELOPER_MODE;
        }
        if (pre_operation_mode_ == DEACTIVATE_MODE && remote_msg_.operation_mode_cmd == NEUTRAL_MODE) {
            operation_mode_ = NEUTRAL_MODE;
        }
        pre_operation_mode_ = operation_mode_;
    }

    void motionCallback(const cargobot_msgs::msg::MotionControl::SharedPtr msg) {
        motion_msg_ = *msg;
        motion_stt_.motion_control = *msg;
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_msg_ = *msg;
    }

    void safetyCallback(const cargobot_msgs::msg::Safety::SharedPtr msg) {
        distance_front_ = msg->sensor_front;
        distance_back_ = msg->sensor_back;
        distance_left_ = msg->sensor_left;
        distance_right_ = msg->sensor_right;
    }

    float generateVelocity(float current_velocity, float desire_velocity) {
        float _set_velocity;
        float delta_vel = desire_velocity - current_velocity;
        if (delta_vel * current_velocity >= 0) {
            int a = (int)(delta_vel / speed_up_velocity_step_);
            if (a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_up_velocity_step_ * sign(delta_vel);
        } else {
            int a = (int)(delta_vel / speed_down_velocity_step_);
            if (a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_down_velocity_step_ * sign(delta_vel);
        }
        return _set_velocity;
    }

    void calSpeedUpAndDown() {
        if (motion_msg_.mode == motion_msg_.AP) {
            speed_down_velocity_step_ = SPEED_DOWN_ACCELERATION_2 / PUBLISH_RATE;
            speed_up_velocity_step_ = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        } else {
            speed_down_velocity_step_ = SPEED_DOWN_ACCELERATION_1 / PUBLISH_RATE;
            speed_up_velocity_step_ = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        if (distance_front_ < THRESHOLD_LIMIT_EME || distance_back_ < THRESHOLD_LIMIT_EME) {
            speed_down_velocity_step_ = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE;
            speed_up_velocity_step_ = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        if (remote_msg_.e_stop) speed_down_velocity_step_ = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE;
    }

    geometry_msgs::msg::Twist safetyControl(geometry_msgs::msg::Twist vel) {
        float current_speed = odom_msg_.twist.twist.linear.x;
        float threshold_limit_min_horizon = THRESHOLD_LIMIT_MIN_H + (float)(0.25 * std::abs(current_speed));
        float dist_front = clip(distance_front_, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H);
        float error_d_f = dist_front - threshold_limit_min_horizon;
        float k_front = error_d_f / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon);
        float v_limit_front = k_front * SPEED_MAX;

        float dist_back = clip(distance_back_, threshold_limit_min_horizon, THRESHOLD_LIMIT_MAX_H);
        float error_d_b = dist_back - threshold_limit_min_horizon;
        float k_back = error_d_b / (THRESHOLD_LIMIT_MAX_H - threshold_limit_min_horizon);
        float v_limit_back = -k_back * SPEED_MAX;

        if (v_limit_back > v_limit_front) {
            v_limit_front = 0;
            v_limit_back = 0;
        }
        if (vel.linear.x < v_limit_back || vel.linear.x > v_limit_front) motion_stt_.linear_limit_flag = true;
        else motion_stt_.linear_limit_flag = false;

        motion_stt_.threshold_linear_below = v_limit_back;
        motion_stt_.threshold_linear_above = v_limit_front;

        vel.linear.x = clip(vel.linear.x, (double)v_limit_back, (double)v_limit_front);

        // Add soft_brake to quickly slow down the robot
        if (current_speed >= 0 && current_speed > v_limit_front) {
            if (current_speed > MIN_SPEED_TO_USE_SOFT_BRAKE &&
                current_speed - vel.linear.x > SOFT_BRAKE_THRESHOLD) {
                vel.linear.x = 0;
            }
        } else if (current_speed < 0 && current_speed < v_limit_back) {
            if (current_speed < -MIN_SPEED_TO_USE_SOFT_BRAKE &&
                vel.linear.x - current_speed > SOFT_BRAKE_THRESHOLD) {
                vel.linear.x = 0;
            }
        }

        float dist_right = clip(distance_right_, 0.0f, THRESHOLD_LIMIT_MAX_V);
        float error_d_r = dist_right - THRESHOLD_LIMIT_MIN_V;
        float k_right = error_d_r / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V);
        double w_limit_right = -k_right * MAX_ANGULAR_VEL;

        float dist_left = clip(distance_left_, 0.0f, THRESHOLD_LIMIT_MAX_V);
        float error_d_l = dist_left - THRESHOLD_LIMIT_MIN_V;
        float k_left = error_d_l / (THRESHOLD_LIMIT_MAX_V - THRESHOLD_LIMIT_MIN_V);
        double w_limit_left = k_left * MAX_ANGULAR_VEL;

        if (w_limit_right > w_limit_left) {
            w_limit_left = (w_limit_left + w_limit_right) / 2;
            w_limit_right = w_limit_left;
        }

        motion_stt_.threshold_angular_below = w_limit_right;
        motion_stt_.threshold_angular_above = w_limit_left;
        
        return vel;
    }

    void motionLoop() {
        cmd_vel_ = geometry_msgs::msg::Twist();
        double current_time = this->now().seconds();

        if (operation_mode_ == NEUTRAL_MODE) {
            if (motion_msg_.motion == motion_msg_.MOVING) {
                if (motion_msg_.mode == motion_msg_.AP) {
                    cmd_vel_ = ap_msg_.ap_vel_cmd;
                } else if (motion_msg_.mode == motion_msg_.AI) {
                    // AI uses last received message, valid for up to 1s
                    if (ai_flag_) {
                        cmd_vel_ = ai_msg_.lane_follow_vel;
                        ai_flag_ = false;
                        ai_timer_ = current_time;
                    } else if (current_time - ai_timer_ < 1.0) {
                        cmd_vel_ = ai_msg_.lane_follow_vel;
                    }
                } else if (motion_msg_.mode == motion_msg_.JOY) {
                    // JOY uses last received message, valid for up to 1s
                    if (joy_flag_) {
                        cmd_vel_ = joy_msg_.joystick_vel_cmd;
                        joy_flag_ = false;
                        joy_timer_ = current_time;
                    } else if (current_time - joy_timer_ < 1.0) {
                        cmd_vel_ = joy_msg_.joystick_vel_cmd;
                    }
                }
            }
        } else if (operation_mode_ == DEVELOPER_MODE) {
            if (motion_msg_.mode == motion_msg_.AP) {
                cmd_vel_ = ap_msg_.ap_vel_cmd;
            } else if (motion_msg_.mode == motion_msg_.AI) {
                if (ai_flag_) {
                    cmd_vel_ = ai_msg_.lane_follow_vel;
                    ai_flag_ = false;
                    ai_timer_ = current_time;
                } else if (current_time - ai_timer_ < 1.0) {
                    cmd_vel_ = ai_msg_.lane_follow_vel;
                }
            } else if (motion_msg_.mode == motion_msg_.JOY) {
                if (joy_flag_) {
                    cmd_vel_ = joy_msg_.joystick_vel_cmd;
                    joy_flag_ = false;
                    joy_timer_ = current_time;
                } else if (current_time - joy_timer_ < 1.0) {
                    cmd_vel_ = joy_msg_.joystick_vel_cmd;
                }
            }
        }

        calSpeedUpAndDown();
        auto vel_cmd_limit = safetyControl(cmd_vel_);

        motion_stt_.cmd_linear_x = vel_cmd_limit.linear.x;
        motion_stt_.cmd_angular_z = vel_cmd_limit.angular.z;
        motion_stt_.header.stamp = this->now();

        // Enable tele-operator to bypass safety in case of stuck
        if (joy_msg_.joy_ready == 2) {
            cmd_vel_pub_->publish(joy_msg_.joystick_vel_cmd);
        } else {
            if (!stuck_flag_ && !remote_msg_.e_stop) cmd_vel_pub_->publish(vel_cmd_limit);
        }

        motion_stt_pub_->publish(motion_stt_);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MotionControlNoMap>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
