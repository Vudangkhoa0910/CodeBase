#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <cargobot_msgs/msg/robot_status.hpp>
#include <cargobot_msgs/msg/drive_state.hpp>
#include <cargobot_msgs/msg/delivery_state.hpp>
#include <cargobot_msgs/msg/cruise_state.hpp>
#include <cargobot_msgs/msg/operation_state.hpp>
#include <cargobot_msgs/msg/battery_status.hpp>
#include <cargobot_msgs/msg/sim_status.hpp>
#include <cargobot_msgs/msg/status.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <nav_msgs/msg/odometry.hpp>

#define BATTERY_MAX 29.4f
#define BATTERY_MIN 21.0f

template<class T>
T clip(T value, T min, T max)
{
    if ( value < min ) return min;
    if ( value > max ) return max;
    return  value ;
}


class StatusRobot : public rclcpp::Node
{
public:
    rclcpp::Subscription<cargobot_msgs::msg::DriveState>::SharedPtr driverState_sub;
    rclcpp::Subscription<cargobot_msgs::msg::DeliveryState>::SharedPtr deliveryState_sub;
    rclcpp::Subscription<cargobot_msgs::msg::CruiseState>::SharedPtr cruiseState_sub;
    rclcpp::Subscription<cargobot_msgs::msg::OperationState>::SharedPtr operationState_sub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_stt_sub;
    rclcpp::Subscription<cargobot_msgs::msg::BatteryStatus>::SharedPtr battery_status_sub;
    rclcpp::Subscription<cargobot_msgs::msg::SimStatus>::SharedPtr sim_status_sub;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    rclcpp::Subscription<cargobot_msgs::msg::Status>::SharedPtr status_sub;
    rclcpp::Publisher<cargobot_msgs::msg::RobotStatus>::SharedPtr robot_status_pub;
    // msg
    cargobot_msgs::msg::RobotStatus robot_status_msg;
    cargobot_msgs::msg::OperationState operation_state_msg;
    cargobot_msgs::msg::DriveState drive_state_msg;
    cargobot_msgs::msg::DeliveryState delivery_state_msg;
    cargobot_msgs::msg::CruiseState cruise_state_msg;
    cargobot_msgs::msg::SimStatus sim_status_msg;
    cargobot_msgs::msg::BatteryStatus battery_status_msg;
    cargobot_msgs::msg::Status status_msg;
    sensor_msgs::msg::NavSatFix gps_msg;
    nav_msgs::msg::Odometry odom_msg;
    std_msgs::msg::Bool lock_stt;
    std::string robot_name;
    std::string version_name;
    bool status_flag = false;
    StatusRobot() : Node("robot_status")
    {
        // Sub
        driverState_sub = this->create_subscription<cargobot_msgs::msg::DriveState>("/drive_state", 10, std::bind(&StatusRobot::driveStateCallback, this, std::placeholders::_1));
        deliveryState_sub = this->create_subscription<cargobot_msgs::msg::DeliveryState>("/delivery_state", 10, std::bind(&StatusRobot::deliveryStateCallback, this, std::placeholders::_1));
        cruiseState_sub = this->create_subscription<cargobot_msgs::msg::CruiseState>("/cruise_state", 10, std::bind(&StatusRobot::cruiseStateCallback, this, std::placeholders::_1));
        operationState_sub = this->create_subscription<cargobot_msgs::msg::OperationState>("/operation_state", 10, std::bind(&StatusRobot::operationStateCallback, this, std::placeholders::_1));
        lock_stt_sub = this->create_subscription<std_msgs::msg::Bool>("/lock_stt", 10, std::bind(&StatusRobot::lockSttCallback, this, std::placeholders::_1));
        sim_status_sub = this->create_subscription<cargobot_msgs::msg::SimStatus>("/sim_status", 10, std::bind(&StatusRobot::simStatusCallback, this, std::placeholders::_1));
        battery_status_sub = this->create_subscription<cargobot_msgs::msg::BatteryStatus>("/battery_status", 10, std::bind(&StatusRobot::batteryStatusCallback, this, std::placeholders::_1));
        status_sub = this->create_subscription<cargobot_msgs::msg::Status>("/status_logs", 10, std::bind(&StatusRobot::statusCallback, this, std::placeholders::_1));
        gps_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>("/ublox/fix", 10, std::bind(&StatusRobot::gpsCallback, this, std::placeholders::_1));
        odom_sub = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&StatusRobot::odomCallback, this, std::placeholders::_1));
        // Removed duplicate /battery_status subscription (was batt_sub → scoutStatusCallback)
        // battery_status_sub already handles this topic via batteryStatusCallback
        robot_status_pub = this->create_publisher<cargobot_msgs::msg::RobotStatus>("robot_status", 10);
        
        // Parameters
        this->declare_parameter("robot_name", "default_robot");
        this->declare_parameter("version_name", "v3");
        robot_name = this->get_parameter("robot_name").as_string();
        version_name = this->get_parameter("version_name").as_string();
    }
    void driveStateCallback(const cargobot_msgs::msg::DriveState::SharedPtr msg)
    {
        drive_state_msg = *msg;
    }
    void deliveryStateCallback(const cargobot_msgs::msg::DeliveryState::SharedPtr msg)
    {
        delivery_state_msg = *msg;
    }
    void cruiseStateCallback(const cargobot_msgs::msg::CruiseState::SharedPtr msg)
    {
        cruise_state_msg = *msg;
    }
    void operationStateCallback(const cargobot_msgs::msg::OperationState::SharedPtr msg)
    {
        operation_state_msg = *msg;
    }
    void lockSttCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        lock_stt = *msg;
    }
    void simStatusCallback(const cargobot_msgs::msg::SimStatus::SharedPtr msg)
    {
        sim_status_msg = *msg;
    }
    void batteryStatusCallback(const cargobot_msgs::msg::BatteryStatus::SharedPtr msg)
    {
        battery_status_msg = *msg;
    }
    void statusCallback(const cargobot_msgs::msg::Status::SharedPtr msg)
    {
        status_flag = true;
        status_msg = *msg;
    }
    void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
    {
        gps_msg = *msg;
    }
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_msg = *msg;
    }
    void statusManager()
    {
        robot_status_msg.robot_name = robot_name;
        robot_status_msg.version_name = version_name;
        robot_status_msg.status = 1;
        robot_status_msg.battery = battery_status_msg;
        robot_status_msg.operation_state = operation_state_msg.operation_mode_state;
        robot_status_msg.drive_state = drive_state_msg.drive_mode_state;
        robot_status_msg.delivery_state = delivery_state_msg.delivery_state_monitor;
        robot_status_msg.cruise_state = cruise_state_msg.cruise_state_monitor;
        robot_status_msg.lid_status = int(lock_stt.data);
        robot_status_msg.sim_status = sim_status_msg;   
        robot_status_msg.contermet_all = status_msg.contermet_all;
        robot_status_msg.gps = gps_msg;
        robot_status_msg.speed = (float)odom_msg.twist.twist.linear.x;
        if (status_msg.error.size()>0) robot_status_msg.error = status_msg.error[0];
        else robot_status_msg.error = 0;
        
        // Always publish robot status for MQTT bridge, set status based on robot readiness
        // Robot is online (status=1) if we have basic sensor data
        // GPS is optional (robot can work indoor without GPS)
        bool has_battery_data = (battery_status_msg.battery_voltage > 0);
        bool has_odom_data = (odom_msg.header.stamp.sec > 0);
        
        // Robot is ready if we have either battery data OR odometry data
        // This allows robot to be online even without GPS
        if (has_battery_data || has_odom_data) {
            robot_status_msg.status = 1; // Robot ready/online
        } else {
            robot_status_msg.status = 0; // Robot not ready
        }  
        robot_status_pub->publish(robot_status_msg);
    }

    rclcpp::TimerBase::SharedPtr timer_;
    void setupTimer()
    {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&StatusRobot::statusManager, this));
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<StatusRobot>();
    node->setupTimer();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
