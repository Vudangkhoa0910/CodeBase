// ROS2 port of OperationModeManager from Bulldog01 ROS1
// Full port with all features from ROS1 version
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <robot_management/robot_const.h>

#include <cargobot_msgs/msg/remote_control.hpp>
#include <cargobot_msgs/msg/delivery_state.hpp>
#include <cargobot_msgs/msg/cruise_state.hpp>
#include <cargobot_msgs/msg/drive_state.hpp>
#include <cargobot_msgs/msg/operation_state.hpp>

// Use message constants to avoid conflicts
using DeliveryState = cargobot_msgs::msg::DeliveryState;
using OperationState = cargobot_msgs::msg::OperationState;
using DriveState = cargobot_msgs::msg::DriveState;
using CruiseState = cargobot_msgs::msg::CruiseState;
#include <cargobot_msgs/msg/lane_following.hpp>
#include <cargobot_msgs/msg/server_command.hpp>
#include <cargobot_msgs/msg/status.hpp>
#include <cargobot_msgs/msg/motion_control.hpp>
#include <cargobot_msgs/msg/joystick_control.hpp>
#include <cargobot_msgs/msg/lid_cmd.hpp>
#include <cargobot_msgs/msg/lid_status.hpp>

#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/int8.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>

template<class T>
T sign(T value)
{
    if (value < 0) return -1;
    if (value > 0) return 1;
    return value;
}

class OperationModeManager : public rclcpp::Node
{
public:
    OperationModeManager() : Node("operation_mode_manager")
    {
        // Subscriptions (QoS = 10 default depth)
        remote_sub_ = this->create_subscription<cargobot_msgs::msg::RemoteControl>(
            "/remote_control", 10, std::bind(&OperationModeManager::remoteCmdCallback, this, std::placeholders::_1));
        joystick_sub_ = this->create_subscription<cargobot_msgs::msg::JoystickControl>(
            "/joystick_control", 10, std::bind(&OperationModeManager::joyCmdCallback, this, std::placeholders::_1));
        server_sub_ = this->create_subscription<cargobot_msgs::msg::ServerCommand>(
            "/server_cmd", 10, std::bind(&OperationModeManager::serverCmdCallback, this, std::placeholders::_1));
        drive_state_sub_ = this->create_subscription<cargobot_msgs::msg::DriveState>(
            "/drive_state", 10, std::bind(&OperationModeManager::driveStateCallback, this, std::placeholders::_1));
        delivery_state_sub_ = this->create_subscription<cargobot_msgs::msg::DeliveryState>(
            "/delivery_state", 10, std::bind(&OperationModeManager::deliveryStateCallback, this, std::placeholders::_1));
        cruise_state_sub_ = this->create_subscription<cargobot_msgs::msg::CruiseState>(
            "/cruise_state", 10, std::bind(&OperationModeManager::cruiseStateCallback, this, std::placeholders::_1));
        lane_follow_sub_ = this->create_subscription<cargobot_msgs::msg::LaneFollowing>(
            "/lane_follow_cmd", 10, std::bind(&OperationModeManager::laneFollowCallback, this, std::placeholders::_1));
        lid_stt_sub_ = this->create_subscription<cargobot_msgs::msg::LidStatus>(
            "/lid/status", 10, std::bind(&OperationModeManager::lidStatusCallback, this, std::placeholders::_1));
        status_sub_ = this->create_subscription<cargobot_msgs::msg::Status>(
            "/status_logs", 10, std::bind(&OperationModeManager::statusCallback, this, std::placeholders::_1));
        high_cmd_sub_ = this->create_subscription<std_msgs::msg::Int8>(
            "/high_cmd", 10, std::bind(&OperationModeManager::highCmdCallback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&OperationModeManager::odomCallback, this, std::placeholders::_1));

        // Publishers
        operation_state_pub_ = this->create_publisher<cargobot_msgs::msg::OperationState>("/operation_state", 10);
        motion_control_pub_ = this->create_publisher<cargobot_msgs::msg::MotionControl>("/motion_control", 10);
        opr_cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/opr_cmd_vel", 10);
        led_pub_ = this->create_publisher<std_msgs::msg::Int16>("/led_mode", 10);
        lid_pub_ = this->create_publisher<cargobot_msgs::msg::LidCmd>("/lid/cmd", 10);
        speaker_pub_ = this->create_publisher<std_msgs::msg::Int8>("/speaker_mode", 10);
        emoji_pub_ = this->create_publisher<std_msgs::msg::Int8>("/emoji_mode", 10);

        // Timers
        // 10 Hz main loop for state machine & infotainment
        main_loop_timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&OperationModeManager::mainLoop, this));
        // 1 Hz publish of operation state
        op_state_timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&OperationModeManager::publishOperationState, this));
    }

private:
    // Callbacks
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) { odom_msg_ = *msg; }
    void highCmdCallback(const std_msgs::msg::Int8::SharedPtr msg) { high_cmd_ = msg->data; }
    void statusCallback(const cargobot_msgs::msg::Status::SharedPtr msg)
    {
        status_msg_ = *msg;
        if (!msg->error.empty()) error_ = msg->error[0]; else error_ = 0;
    }
    void remoteCmdCallback(const cargobot_msgs::msg::RemoteControl::SharedPtr msg)
    {
        if (remote_msg_.operation_mode_cmd != msg->operation_mode_cmd)
        {
            remote_msg_.operation_mode_cmd = msg->operation_mode_cmd;
            remote_callback_flag_ = true;
        }
        
        remote_msg_.open_lid_cmd = msg->open_lid_cmd;
        remote_msg_.direct_high_cmd = msg->direct_high_cmd;
        remote_msg_.e_stop = msg->e_stop;
        
        // Handle lid request from remote (full logic from ROS1)
        if (lid_stt_msg_.status == lid_stt_msg_.CLOSE)
        {
            if (remote_msg_.open_lid_cmd == 1) 
            {
                openLid(lid_cmd_msg_.OPEN);
                remote_msg_.open_lid_cmd = 0;
                pre_lid_cmd_ = lid_cmd_msg_.OPEN;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.OPEN)
        {
            // reset flag when already OPEN, don't execute command
            if (remote_msg_.open_lid_cmd == 1) 
            {
                RCLCPP_INFO(get_logger(), "[LID] Already OPEN, ignoring remote OPEN command");
                remote_msg_.open_lid_cmd = 0;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.RUN)
        {
            // reset flag when RUN (opening/closing), don't execute command
            if (remote_msg_.open_lid_cmd == 1) 
            {
                RCLCPP_INFO(get_logger(), "[LID] Lid is RUNNING, ignoring remote command");
                remote_msg_.open_lid_cmd = 0;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.STUCK)
        {
            if (remote_msg_.open_lid_cmd == 1) 
            {
                openLid(pre_lid_cmd_);
                remote_msg_.open_lid_cmd = 0;
            }
        }
        
        remote_msg_.enable_collect_data = msg->enable_collect_data;
        if (remote_msg_.enable_collect_data)
        {
            setSpeaker(1);
            remote_msg_.enable_collect_data = 0;
        }
    }
    
    void joyCmdCallback(const cargobot_msgs::msg::JoystickControl::SharedPtr msg)
    {
        joy_msg_ = *msg;
        if (joy_msg_.enable_horn) 
        { 
            setSpeaker(1); 
            joy_msg_.enable_horn = 0; 
        }
    }
    void serverCmdCallback(const cargobot_msgs::msg::ServerCommand::SharedPtr msg)
    {
        server_callback_flag_ = true;
        server_msg_ = *msg;
    }
    void driveStateCallback(const cargobot_msgs::msg::DriveState::SharedPtr msg) 
    { 
        drive_state_msg_ = *msg; 
        int drive_state = msg->drive_mode_state;
    }
    void deliveryStateCallback(const cargobot_msgs::msg::DeliveryState::SharedPtr msg) { delivery_state_msg_ = *msg; }
    void cruiseStateCallback(const cargobot_msgs::msg::CruiseState::SharedPtr msg) { cruise_state_msg_ = *msg; }
    void laneFollowCallback(const cargobot_msgs::msg::LaneFollowing::SharedPtr msg) { lane_follow_msg_ = *msg; }
    void lidStatusCallback(const cargobot_msgs::msg::LidStatus::SharedPtr msg) { lid_stt_msg_ = *msg; }

    // Helpers
    void setLed(int mode)
    {
        std_msgs::msg::Int16 m; m.data = mode; led_pub_->publish(m);
    }
    void openLid(uint8_t cmd)
    {
        cargobot_msgs::msg::LidCmd m; m.lid_cmd = cmd; lid_pub_->publish(m);
    }
    void setSpeaker(int mode)
    {
        std_msgs::msg::Int8 m; m.data = mode; speaker_pub_->publish(m);
    }
    void setEmoji(int mode)
    {
        std_msgs::msg::Int8 m; m.data = mode; emoji_pub_->publish(m);
    }

    void deactivateMode()
    {
        if (operation_state_ != OperationState::DEACTIVATE)
            RCLCPP_INFO(get_logger(), "Entering Deactivate Mode.");
        operation_state_ = OperationState::DEACTIVATE;
        operation_state_msg_.operation_mode_state = OperationState::DEACTIVATE;
        motion_control_msg_.motion = motion_control_msg_.STOP;
        motion_control_pub_->publish(motion_control_msg_);
    }
    
    void developerMode()
    {
        if (operation_state_ != OperationState::DEVELOPER)
            RCLCPP_INFO(get_logger(), "Entering Developer Mode.");
        operation_state_ = OperationState::DEVELOPER;
        operation_state_msg_.operation_mode_state = OperationState::DEVELOPER;
        int e_stop = remote_msg_.e_stop;
        int drive_state = drive_state_msg_.drive_mode_state;
        
        // Set mode based on drive state (from ROS1)
        switch (drive_state)
        {
        case DriveState::RC_MODE:
            motion_control_msg_.mode = motion_control_msg_.RC;
            break;
        case DriveState::JOYSTICK_MODE:
            motion_control_msg_.mode = motion_control_msg_.JOY;
            break;
        case DriveState::AP_MODE:
            motion_control_msg_.mode = motion_control_msg_.AI;
            break;
        default:
            break;
        }

        motion_control_msg_.motion = motion_control_msg_.STOP;
        motion_control_pub_->publish(motion_control_msg_);

        // Enable/Disable motion control when in developer mode
        if (e_stop == 0)
        {
            motion_control_msg_.motion = motion_control_msg_.MOVING;
            motion_control_pub_->publish(motion_control_msg_);
        }
        else
        {
            motion_control_msg_.motion = motion_control_msg_.STOP;
            motion_control_pub_->publish(motion_control_msg_);
        }
    }

    void deliveryMode()
    {
        if (operation_state_ != OperationState::DELIVERY)
            RCLCPP_INFO(get_logger(), "Entering Delivery Mode.");
        operation_state_ = OperationState::DELIVERY;
        operation_state_msg_.operation_mode_state = OperationState::DELIVERY;
        int delivery_state = delivery_state_msg_.delivery_state_monitor;
        int drive_state = drive_state_msg_.drive_mode_state;
        int e_stop = remote_msg_.e_stop;
        bool lid_stt = lock_stt_;
        
        // RC drive or tele
        switch (drive_state)
        {
        case DriveState::RC_MODE:
            motion_control_msg_.motion = motion_control_msg_.MOVING;
            motion_control_msg_.mode = motion_control_msg_.RC;
            break;
        case DriveState::JOYSTICK_MODE:
            motion_control_msg_.motion = motion_control_msg_.MOVING;
            motion_control_msg_.mode = motion_control_msg_.JOY;
            break;
        case DriveState::AP_MODE:
            if (delivery_state == DeliveryState::STORE_COMING || delivery_state == DeliveryState::CUSTOMER_COMING) // lane_follow_drive
            {
                motion_control_msg_.motion = motion_control_msg_.MOVING;
                motion_control_msg_.mode = motion_control_msg_.AI;
            }
            else
            {
                motion_control_msg_.motion = motion_control_msg_.STOP;
                motion_control_msg_.mode = motion_control_msg_.AI;
            }
            break;
        default:
            break;
        }
        if (e_stop == 1)
        {
            motion_control_msg_.motion = motion_control_msg_.STOP;
        }
        motion_control_pub_->publish(motion_control_msg_);
    }
    
    void cruiseMode()
    {
        if (operation_state_ != OperationState::CRUISE)
            RCLCPP_INFO(get_logger(), "Entering Cruise Mode.");
        operation_state_ = OperationState::CRUISE;
        operation_state_msg_.operation_mode_state = OperationState::CRUISE;
        int cruise_state = cruise_state_msg_.cruise_state_monitor;
        int drive_state = drive_state_msg_.drive_mode_state;
        int e_stop = remote_msg_.e_stop;
        
        // RC drive or tele
        if (e_stop == 0)
        {
            switch (drive_state)
            {
            case DriveState::RC_MODE:
                motion_control_msg_.motion = motion_control_msg_.MOVING;
                motion_control_msg_.mode = motion_control_msg_.RC;
                motion_control_pub_->publish(motion_control_msg_);
                break;
            case DriveState::JOYSTICK_MODE:
                motion_control_msg_.motion = motion_control_msg_.MOVING;
                motion_control_msg_.mode = motion_control_msg_.JOY;
                motion_control_pub_->publish(motion_control_msg_);
                break;
            case DriveState::AP_MODE:
                if (cruise_state == CruiseState::CHECK_POINT_COMING) // lane_follow_drive
                {
                    motion_control_msg_.motion = motion_control_msg_.MOVING;
                    motion_control_msg_.mode = motion_control_msg_.AI;
                    motion_control_pub_->publish(motion_control_msg_);
                }
                else
                {
                    motion_control_msg_.motion = motion_control_msg_.STOP;
                    motion_control_msg_.mode = motion_control_msg_.AI;
                    motion_control_pub_->publish(motion_control_msg_);
                }
                break;
            default:
                break;
            }
        }
        else
        {
            motion_control_msg_.motion = motion_control_msg_.STOP;
        }
        motion_control_pub_->publish(motion_control_msg_);
    }

    void infotainment()
    {
        // msg
        int drive_state = drive_state_msg_.drive_mode_state;
        int operation_state_val = operation_state_msg_.operation_mode_state;
        int delivery_state = delivery_state_msg_.delivery_state_monitor;
        int remote_open_lid_cmd = remote_msg_.open_lid_cmd;
        int server_open_lid_cmd = 0;
        // cmd
        int led_mode = 0;
        int speaker_mode = 0;
        int emoji_mode = 0;

        server_open_lid_cmd = server_msg_.open_lid_cmd;

        // Handle all lid status (from ROS1)
        if (lid_stt_msg_.status == lid_stt_msg_.CLOSE)
        {
            if (remote_open_lid_cmd == 1) 
            {
                openLid(lid_cmd_msg_.OPEN);
                remote_msg_.open_lid_cmd = 0;
                pre_lid_cmd_ = lid_cmd_msg_.OPEN;
            }
            else if (server_open_lid_cmd == 1) 
            { 
                openLid(lid_cmd_msg_.OPEN);
                server_msg_.open_lid_cmd = 0;
                pre_lid_cmd_ = lid_cmd_msg_.OPEN;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.OPEN)
        {
            // reset flag when already OPEN, don't execute command
            if (remote_open_lid_cmd == 1) 
            {
                RCLCPP_INFO(get_logger(), "[LID] Already OPEN, ignoring remote OPEN command");
                remote_msg_.open_lid_cmd = 0;
            }
            else if (server_open_lid_cmd == 1) 
            { 
                RCLCPP_INFO(get_logger(), "[LID] Already OPEN, ignoring server OPEN command");
                server_msg_.open_lid_cmd = 0;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.RUN)
        {
            // reset flag when RUN (opening/closing), don't execute command
            if (remote_open_lid_cmd == 1) 
            {
                RCLCPP_INFO(get_logger(), "[LID] Lid is RUNNING, ignoring remote command");
                remote_msg_.open_lid_cmd = 0;
            }
            else if (server_open_lid_cmd == 1) 
            { 
                RCLCPP_INFO(get_logger(), "[LID] Lid is RUNNING, ignoring server command");
                server_msg_.open_lid_cmd = 0;
            }
        }
        else if (lid_stt_msg_.status == lid_stt_msg_.STUCK)
        {
            if (remote_open_lid_cmd == 1) 
            {
                openLid(pre_lid_cmd_);
                remote_msg_.open_lid_cmd = 0;
            }
            else if (server_open_lid_cmd == 1) 
            { 
                openLid(pre_lid_cmd_);
                server_msg_.open_lid_cmd = 0;
            }
        }
        
        if (operation_state_val == OperationState::DELIVERY || 
            operation_state_val == OperationState::CRUISE || 
            operation_state_val == OperationState::DEVELOPER)
        {
            if (drive_state == DriveState::AP_MODE)
            {
                led_mode = 2; // AI
                if (odom_msg_.twist.twist.angular.z > 0.05) led_mode = 3;
                else if (odom_msg_.twist.twist.angular.z < -0.05) led_mode = 5;
                if (remote_msg_.direct_high_cmd > 0) led_mode = 3;
                else if (remote_msg_.direct_high_cmd < 0) led_mode = 5;
                if (error_ != 0) led_mode = error_ + drive_state * 10; 
            }
            else
            {
                led_mode = 1;  // tele or RC   
                if (odom_msg_.twist.twist.angular.z > 0.05) led_mode = 4;
                else if (odom_msg_.twist.twist.angular.z < -0.05) led_mode = 6;
                if (remote_msg_.direct_high_cmd > 0) led_mode = 4;
                else if (remote_msg_.direct_high_cmd < 0) led_mode = 6;
            } 
        }
        // publish cmd
        setLed(led_mode);
    }

    void run(int state)
    {
        switch (state)
        {
        case OperationState::DEACTIVATE:
            deactivateMode();
            break;
        case OperationState::DEVELOPER:
            developerMode();
            break;
        case OperationState::DELIVERY:
            deliveryMode();
            break;
        case OperationState::CRUISE:
            cruiseMode();
            break;
        default:
            break;
        }
        infotainment();
    }

    int checkNewState()
    {
        int new_operation_state = operation_state_;
        int drive_ap_ready = drive_state_msg_.drive_ap_ready;
        int remote_opr_sw = -1;
        int server_opr_sw = -1;
        int delivery_state = delivery_state_msg_.delivery_state_monitor;
        
        if (remote_callback_flag_ || operation_state_ != OperationState::CRUISE)
        {
            remote_opr_sw = remote_msg_.operation_mode_cmd;
            remote_callback_flag_ = false;
        }
        if (server_callback_flag_) 
        { 
            server_opr_sw = server_msg_.operation_mode;
            server_callback_flag_ = false;
        }
        drive_ap_ready = drive_state_msg_.drive_ap_ready;
        
        switch (operation_state_)
        {
        case OperationState::DEACTIVATE: // deactivate
            if (error_ == 0 || error_ == 102)
            {
                if (server_opr_sw == 1) new_operation_state = OperationState::DELIVERY;
                if (server_opr_sw == 2) new_operation_state = OperationState::CRUISE;
                if (remote_opr_sw == 1) new_operation_state = OperationState::DELIVERY;  // delivery
                else if (remote_opr_sw == 2) new_operation_state = OperationState::DEVELOPER;  // developer
                if (error_ == 0 && pre_OPR_ != OperationState::DEACTIVATE)
                {
                    new_operation_state = pre_OPR_;
                    pre_OPR_ = OperationState::DEACTIVATE;
                }
            }
            break;

        case OperationState::DEVELOPER: // developer
            if (remote_opr_sw == 0) new_operation_state = OperationState::DEACTIVATE;  // deactivate
            else if (remote_opr_sw == 1) new_operation_state = OperationState::DELIVERY;  // delivery
            if (error_ > 0 && error_ != 102)
            {
                new_operation_state = OperationState::DEACTIVATE;
                pre_OPR_ = OperationState::DEVELOPER;
            }
            break;

        case OperationState::DELIVERY: // delivery
            if (server_opr_sw == 0) new_operation_state = OperationState::DEACTIVATE;
            if (server_opr_sw == 2) new_operation_state = OperationState::CRUISE;
            if (remote_opr_sw == 0) new_operation_state = OperationState::DEACTIVATE;  // deactivate
            else if (remote_opr_sw == 2) new_operation_state = OperationState::DEVELOPER;  // developer
            if (error_ > 0 && error_ != 102 && error_ != 106)
            {
                new_operation_state = OperationState::DEACTIVATE;
                pre_OPR_ = OperationState::DELIVERY;
            }
            break;
            
        case OperationState::CRUISE:
            if (server_opr_sw == 0) new_operation_state = OperationState::DEACTIVATE;
            if (server_opr_sw == 1) new_operation_state = OperationState::DELIVERY;
            if (remote_opr_sw == 0) new_operation_state = OperationState::DEACTIVATE;  // deactivate
            else if (remote_opr_sw == 2) new_operation_state = OperationState::DEVELOPER;  // developer
            if (error_ > 0 && error_ != 102 && error_ != 106)
            {
                new_operation_state = OperationState::DEACTIVATE;
                pre_OPR_ = OperationState::CRUISE;
            }
            break;
        default:
            break;
        }
        return new_operation_state;
    }

    void resetFlag(void)
    {
        remote_callback_flag_ = false;
    }

    void mainLoop()
    {
        // Always run state machine and infotainment (from ROS1)
        int state = checkNewState();
        run(state);
    }

    void publishOperationState()
    {
        operation_state_pub_->publish(operation_state_msg_);
    }

    // Members
    // Subs
    rclcpp::Subscription<cargobot_msgs::msg::RemoteControl>::SharedPtr remote_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::JoystickControl>::SharedPtr joystick_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::ServerCommand>::SharedPtr server_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::DriveState>::SharedPtr drive_state_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::DeliveryState>::SharedPtr delivery_state_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::CruiseState>::SharedPtr cruise_state_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::LaneFollowing>::SharedPtr lane_follow_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::LidStatus>::SharedPtr lid_stt_sub_;
    rclcpp::Subscription<cargobot_msgs::msg::Status>::SharedPtr status_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr high_cmd_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    // Pubs
    rclcpp::Publisher<cargobot_msgs::msg::OperationState>::SharedPtr operation_state_pub_;
    rclcpp::Publisher<cargobot_msgs::msg::MotionControl>::SharedPtr motion_control_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr opr_cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr led_pub_;
    rclcpp::Publisher<cargobot_msgs::msg::LidCmd>::SharedPtr lid_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr speaker_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr emoji_pub_;

    // Timers
    rclcpp::TimerBase::SharedPtr main_loop_timer_;
    rclcpp::TimerBase::SharedPtr op_state_timer_;

    // Cached messages
    cargobot_msgs::msg::DriveState drive_state_msg_;
    cargobot_msgs::msg::DeliveryState delivery_state_msg_;
    cargobot_msgs::msg::CruiseState cruise_state_msg_;
    cargobot_msgs::msg::RemoteControl remote_msg_;
    cargobot_msgs::msg::LaneFollowing lane_follow_msg_;
    cargobot_msgs::msg::ServerCommand server_msg_;
    cargobot_msgs::msg::OperationState operation_state_msg_;
    cargobot_msgs::msg::MotionControl motion_control_msg_;
    cargobot_msgs::msg::JoystickControl joy_msg_;
    cargobot_msgs::msg::LidStatus lid_stt_msg_;
    cargobot_msgs::msg::LidCmd lid_cmd_msg_;
    cargobot_msgs::msg::Status status_msg_;
    nav_msgs::msg::Odometry odom_msg_;

    int error_ = 0;
    int high_cmd_ = 0;
    int operation_state_ = OperationState::DEACTIVATE;
    int pre_OPR_ = OperationState::DEACTIVATE;
    bool lock_stt_ = false;
    bool server_callback_flag_ = false;
    bool remote_callback_flag_ = false;
    uint8_t pre_lid_cmd_ = 0;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OperationModeManager>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
