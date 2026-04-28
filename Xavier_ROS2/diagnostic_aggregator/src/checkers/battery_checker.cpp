#include "diagnostic_aggregator/checkers/battery_checker.hpp"

namespace diagnostic_aggregator
{

BatteryChecker::BatteryChecker(rclcpp::Node::SharedPtr node, const std::string& topic)
  : DeviceCheckerBase(node), topic_(topic)
{
  sub_ = node_->create_subscription<cargobot_msgs::msg::RobotStatus>(
    topic_, 10,
    std::bind(&BatteryChecker::robotStatusCallback, this, std::placeholders::_1));
}

void BatteryChecker::robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg)
{
  battery_voltage_ = msg->battery.battery_voltage;
  battery_percent_ = msg->battery.battery_percent;
  last_data_time_ = node_->now();
  has_received_data_ = true;
}

CheckResult BatteryChecker::check()
{
  // 1. Check if we've received data
  if (!has_received_data_) {
    return CheckResult(WARNING, "Battery", "No data received");
  }
  
  // 2. Check timeout (5s for battery)
  if (isTimeout(TIMEOUT_SEC)) {
    return CheckResult(WARNING, "Battery", "Timeout >5s");
  }
  
  // 3. Check voltage validity
  if (battery_voltage_ == 0) {
    return CheckResult(WARNING, "Battery", "Invalid voltage reading (0)");
  }
  
  // 4. Check voltage level (voltage / 10 = actual volts)
  double voltage = battery_voltage_ / 10.0;
  if (voltage < MIN_VOLTAGE) {
    return CheckResult(WARNING, "Battery", 
                      "Low voltage: " + std::to_string(voltage) + "V");
  }
  
  return CheckResult(OK, "Battery", "OK (" + std::to_string(voltage) + "V)");
}

Tier BatteryChecker::getTier() const
{
  return IMPORTANT;
}

std::string BatteryChecker::getName() const
{
  return "Battery";
}

} // namespace diagnostic_aggregator
