#include "diagnostic_aggregator/checkers/motor_checker.hpp"

namespace diagnostic_aggregator
{

MotorChecker::MotorChecker(rclcpp::Node::SharedPtr node,
                           const std::string& topic,
                           const std::string& serial_port)
  : DeviceCheckerBase(node), topic_(topic), serial_port_(serial_port)
{
  sub_ = node_->create_subscription<cargobot_msgs::msg::RobotStatus>(
    topic_, 10,
    std::bind(&MotorChecker::robotStatusCallback, this, std::placeholders::_1));
}

void MotorChecker::robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg)
{
  (void)msg;  // Motor data inside RobotStatus
  last_data_time_ = node_->now();
  has_received_data_ = true;
}

CheckResult MotorChecker::check()
{
  // Motor communicates via CAN bus, no serial port check needed
  
  // 1. Check if we've received data
  if (!has_received_data_) {
    return CheckResult(ERROR, "Motor", "No data from /robot_status");
  }
  
  // 2. Check timeout
  if (isTimeout(TIMEOUT_SEC)) {
    return CheckResult(ERROR, "Motor", "Timeout >1s");
  }
  
  return CheckResult(OK, "Motor", "OK");
}

Tier MotorChecker::getTier() const
{
  return CRITICAL;
}

std::string MotorChecker::getName() const
{
  return "Motor";
}

} // namespace diagnostic_aggregator
