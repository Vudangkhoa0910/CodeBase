#include "diagnostic_aggregator/checkers/sonar_checker.hpp"

namespace diagnostic_aggregator
{

SonarChecker::SonarChecker(rclcpp::Node::SharedPtr node,
                           const std::string& topic,
                           Position position)
  : DeviceCheckerBase(node), topic_(topic), position_(position)
{
  sub_ = node_->create_subscription<cargobot_msgs::msg::RobotStatus>(
    topic_, 10,
    std::bind(&SonarChecker::robotStatusCallback, this, std::placeholders::_1));
}

void SonarChecker::robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg)
{
  (void)msg;  // Sonar data inside RobotStatus (not implemented in detail here)
  last_data_time_ = node_->now();
  has_received_data_ = true;
}

CheckResult SonarChecker::check()
{
  // 1. Check if we've received data
  if (!has_received_data_) {
    if (position_ == BACK) {
      return CheckResult(ERROR, getName(), "No data from /robot_status");
    } else {
      return CheckResult(WARNING, getName(), "No data from /robot_status");
    }
  }
  
  // 2. Check timeout
  if (isTimeout(TIMEOUT_SEC)) {
    if (position_ == BACK) {
      return CheckResult(ERROR, getName(), "Timeout >1s");
    } else {
      return CheckResult(WARNING, getName(), "Timeout >1s");
    }
  }
  
  return CheckResult(OK, getName(), "OK");
}

Tier SonarChecker::getTier() const
{
  return (position_ == BACK) ? CRITICAL : IMPORTANT;
}

std::string SonarChecker::getName() const
{
  switch (position_) {
    case BACK:  return "Sonar_Back";
    case FRONT: return "Sonar_Front";
    case LEFT:  return "Sonar_Left";
    case RIGHT: return "Sonar_Right";
    default:    return "Sonar_Unknown";
  }
}

} // namespace diagnostic_aggregator
