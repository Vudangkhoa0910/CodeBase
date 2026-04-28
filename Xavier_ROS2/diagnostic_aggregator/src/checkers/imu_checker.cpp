#include "diagnostic_aggregator/checkers/imu_checker.hpp"

namespace diagnostic_aggregator
{

ImuChecker::ImuChecker(rclcpp::Node::SharedPtr node,
                       const std::string& topic,
                       const std::string& serial_port)
  : DeviceCheckerBase(node), topic_(topic), serial_port_(serial_port)
{
  sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    topic_, 10,
    std::bind(&ImuChecker::imuCallback, this, std::placeholders::_1));
}

void ImuChecker::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  (void)msg;  // Could check calibration here if needed
  last_data_time_ = node_->now();
  has_received_data_ = true;
}

CheckResult ImuChecker::check()
{
  // 1. Check serial port
  if (!serialPortExists(serial_port_)) {
    return CheckResult(WARNING, "IMU", "Serial port not found: " + serial_port_);
  }
  
  // 2. Check if we've received data
  if (!has_received_data_) {
    return CheckResult(WARNING, "IMU", "No data received");
  }
  
  // 3. Check timeout (2s for IMU)
  if (isTimeout(TIMEOUT_SEC)) {
    return CheckResult(WARNING, "IMU", "Timeout >2s");
  }
  
  return CheckResult(OK, "IMU", "OK");
}

Tier ImuChecker::getTier() const
{
  return OPTIONAL;
}

std::string ImuChecker::getName() const
{
  return "IMU";
}

} // namespace diagnostic_aggregator
