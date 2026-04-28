#include "diagnostic_aggregator/checkers/gps_checker.hpp"

namespace diagnostic_aggregator
{

GpsChecker::GpsChecker(rclcpp::Node::SharedPtr node, const std::string& topic)
  : DeviceCheckerBase(node), topic_(topic)
{
  sub_ = node_->create_subscription<cargobot_msgs::msg::RobotStatus>(
    topic_, 10,
    std::bind(&GpsChecker::robotStatusCallback, this, std::placeholders::_1));
}

void GpsChecker::robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg)
{
  gps_fix_status_ = msg->gps.status.status;
  last_data_time_ = node_->now();
  has_received_data_ = true;
}

CheckResult GpsChecker::check()
{
  // 1. Check if we've received data
  if (!has_received_data_) {
    return CheckResult(WARNING, "GPS", "No data received");
  }
  
  // 2. Check timeout
  if (isTimeout(TIMEOUT_SEC)) {
    return CheckResult(WARNING, "GPS", "Timeout >5s");
  }
  
  // 3. Check fix status (-1 = NO_FIX)
  if (gps_fix_status_ < 0) {
    return CheckResult(WARNING, "GPS", "No GPS fix");
  }
  
  return CheckResult(OK, "GPS", "OK (fix status: " + std::to_string(gps_fix_status_) + ")");
}

Tier GpsChecker::getTier() const
{
  return OPTIONAL;
}

std::string GpsChecker::getName() const
{
  return "GPS";
}

} // namespace diagnostic_aggregator
