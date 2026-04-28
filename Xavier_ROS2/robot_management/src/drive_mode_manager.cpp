#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <cargobot_msgs/msg/remote_control.hpp>
#include <cargobot_msgs/msg/drive_state.hpp>
#include <cargobot_msgs/msg/server_command.hpp>
#include <cargobot_msgs/msg/ap_control.hpp>
#include <cargobot_msgs/msg/joystick_control.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/int32.hpp>
#include <robot_management/robot_const.h>

// Use message constants to avoid conflicts
using DriveState = cargobot_msgs::msg::DriveState;

// #define RC_MODE       0
// #define TELE_MODE     1
// #define AP_MODE       2
// #define JOYSTICK_MODE 3

class DriveModeManager : public rclcpp::Node
{
public:
    // sub 
    rclcpp::Subscription<cargobot_msgs::msg::RemoteControl>::SharedPtr remote_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::ServerCommand>::SharedPtr server_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::ApControl>::SharedPtr apcontrol_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::JoystickControl>::SharedPtr joystick_subscriber;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr client_subscriber;

    // pub
    rclcpp::Publisher<cargobot_msgs::msg::DriveState>::SharedPtr drive_state_publisher;

    //msg
    cargobot_msgs::msg::RemoteControl remote_msg;
    cargobot_msgs::msg::ServerCommand server_msg;
    cargobot_msgs::msg::ApControl     apcontrol_msg;
    cargobot_msgs::msg::JoystickControl joystick_msg;
    cargobot_msgs::msg::DriveState drive_state_msg;


    bool server_callback_flag = false;
    int drive_state = DriveState::RC_MODE;
    bool client_connect = false;

    DriveModeManager() : Node("drive_mode_manager")
    {
        remote_subscriber = this->create_subscription<cargobot_msgs::msg::RemoteControl>(
            "/remote_control", 10, std::bind(&DriveModeManager::remoteCmdCallback, this, std::placeholders::_1));
        server_subscriber = this->create_subscription<cargobot_msgs::msg::ServerCommand>(
            "/server_cmd", 10, std::bind(&DriveModeManager::serverCmdCallback, this, std::placeholders::_1));
        apcontrol_subscriber = this->create_subscription<cargobot_msgs::msg::ApControl>(
            "/ap_control", 10, std::bind(&DriveModeManager::apCmdCallback, this, std::placeholders::_1));
        joystick_subscriber = this->create_subscription<cargobot_msgs::msg::JoystickControl>(
            "/joystick_control", 10, std::bind(&DriveModeManager::joystickCallback, this, std::placeholders::_1));
        client_subscriber = this->create_subscription<std_msgs::msg::Int32>(
            "/client_count", 10, std::bind(&DriveModeManager::clientCountCallback, this, std::placeholders::_1));
        
        drive_state_publisher = this->create_publisher<cargobot_msgs::msg::DriveState>("drive_state", 10);    
    }
    void remoteCmdCallback(const cargobot_msgs::msg::RemoteControl::SharedPtr msg)
    {
        remote_msg = *msg;
    }
    void serverCmdCallback(const cargobot_msgs::msg::ServerCommand::SharedPtr msg)
    {
        server_callback_flag = true;
        server_msg = *msg;
    }
    void apCmdCallback(const cargobot_msgs::msg::ApControl::SharedPtr msg)
    {
        apcontrol_msg = *msg;
    }
    void joystickCallback(const cargobot_msgs::msg::JoystickControl::SharedPtr msg)
    {
        joystick_msg = *msg;
    }
    void clientCountCallback(const std_msgs::msg::Int32::SharedPtr msg)
    {
        if (msg->data > 0) client_connect = true;
        else client_connect = false;
    }
    void rcMode(){
        if (drive_state != DriveState::RC_MODE)
            RCLCPP_INFO(this->get_logger(), "In RC Drive Mode");
        geometry_msgs::msg::Twist rc_cmd_vel;
        drive_state = DriveState::RC_MODE;
        rc_cmd_vel = remote_msg.remote_vel_cmd;
        drive_state_msg.drive_mode_state = DriveState::RC_MODE;
        drive_state_msg.drive_ap_ready = apcontrol_msg.ap_ready;
        drive_state_msg.drive_velocity = rc_cmd_vel;
        drive_state_publisher->publish(drive_state_msg);
        // std::cout <<"drive_state_msg: " << drive_state_msg.drive_ap_ready << " apcontrol_msg.ap_ready:" << apcontrol_msg.ap_ready << std::endl;
    }
    void teleMode()
    {
        if (drive_state != DriveState::TELE_MODE)
            RCLCPP_INFO(this->get_logger(), "In TELE Drive Mode");
        drive_state = DriveState::TELE_MODE;
        geometry_msgs::msg::Twist tele_cmd_vel;
        drive_state_msg.drive_mode_state = DriveState::TELE_MODE;
        if (client_connect)
        {
            tele_cmd_vel.linear.x = server_msg.tele_cmd_vel.linear.x;
            tele_cmd_vel.angular.z = server_msg.tele_cmd_vel.angular.z * 0.5;
            drive_state_msg.drive_tele_ready = 1;
            drive_state_msg.drive_velocity = tele_cmd_vel;
        }
        else
        {
            drive_state_msg.drive_tele_ready = 0;
            drive_state_msg.drive_velocity = tele_cmd_vel;
        }
        drive_state_publisher->publish(drive_state_msg);
    }
    void apMode()
    {
        if (drive_state != DriveState::AP_MODE)
            RCLCPP_INFO(this->get_logger(), "In AP Drive Mode");
        drive_state = DriveState::AP_MODE;
        geometry_msgs::msg::Twist ap_cmd_vel;
        drive_state_msg.drive_mode_state = DriveState::AP_MODE;
        if (apcontrol_msg.ap_ready == 1)
        {
            ap_cmd_vel = apcontrol_msg.ap_vel_cmd;
            drive_state_msg.drive_ap_ready = 1;
            drive_state_msg.drive_velocity = ap_cmd_vel;
            // std::cout << " Linear : " <<ap_cmd_vel.linear.x << " Linear2: " << apcontrol_msg.ap_vel_cmd.linear.x << std::endl;
        }
        else
        {
            drive_state_msg.drive_ap_ready = 0;
            drive_state_msg.drive_velocity = ap_cmd_vel;
        }
        drive_state_publisher->publish(drive_state_msg);
    }
    void joystickMode()
    {
        if (drive_state != DriveState::JOYSTICK_MODE)
            RCLCPP_INFO(this->get_logger(), "In JoyStick Drive Mode");
        drive_state = DriveState::JOYSTICK_MODE;
        geometry_msgs::msg::Twist joystick_cmd_vel;
        drive_state_msg.drive_mode_state = DriveState::JOYSTICK_MODE;
        joystick_cmd_vel = joystick_msg.joystick_vel_cmd;
        drive_state_msg.drive_joy_ready = 1;
        drive_state_msg.drive_velocity = joystick_cmd_vel;
        drive_state_publisher->publish(drive_state_msg);
    }
    void run(int state)
    {
        switch (state)
        {
        case DriveState::RC_MODE:
            rcMode();
            break;
        case DriveState::TELE_MODE:
            teleMode();
            break;
        case DriveState::AP_MODE:
            apMode();
            break;
        case DriveState::JOYSTICK_MODE:
            joystickMode();
            break;
        default:
            break;
        }
    }
    int checkNewState()
    {
        int new_drive_state = drive_state;
        int joystick_sw = joystick_msg.enable_joy_drive_mode;
        int server_sw = server_msg.drive_tele_mode;
        int remote_sw = remote_msg.enable_rc_drive_mode;
        RCLCPP_DEBUG(this->get_logger(),
            "Current drive_state=%d, joystick_sw=%d, server_sw=%d, remote_sw=%d", 
            drive_state, joystick_sw, server_sw, remote_sw);
        switch (drive_state)
        {
        case DriveState::RC_MODE:
            if (remote_sw == 0) new_drive_state = DriveState::AP_MODE;   
            break;
        case DriveState::TELE_MODE:
            if (server_sw == 0 && server_callback_flag) 
            { 
                new_drive_state = DriveState::AP_MODE;
                server_callback_flag = false;
            }
            if (joystick_sw == 1) new_drive_state = DriveState::JOYSTICK_MODE;
            if (remote_sw == 1) new_drive_state = DriveState::RC_MODE;
            break;
        case DriveState::AP_MODE:
            if (server_sw == 1 && server_callback_flag ) 
            { 
                new_drive_state = DriveState::TELE_MODE;
                server_callback_flag = false;
            }
            if (joystick_sw == 1) new_drive_state = DriveState::JOYSTICK_MODE; 
            if (remote_sw == 1)  new_drive_state = DriveState::RC_MODE;
            break;
        case DriveState::JOYSTICK_MODE:
            if (joystick_sw == 0 ) new_drive_state = DriveState::AP_MODE;
            if (remote_sw == 1) new_drive_state = DriveState::RC_MODE;
            break;    
        default:
            break;
        } 
        return new_drive_state;
    }
    void manageDriveModeOnce()
    {
        int state = checkNewState();
        run(state);
    }
    void setupTimer()
    {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&DriveModeManager::manageDriveModeOnce, this)); // 10Hz
    }
private:
    rclcpp::TimerBase::SharedPtr timer_;
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto drive_mode_manager = std::make_shared<DriveModeManager>();
    drive_mode_manager->setupTimer();
    rclcpp::spin(drive_mode_manager);
    rclcpp::shutdown();
    return 0;
}