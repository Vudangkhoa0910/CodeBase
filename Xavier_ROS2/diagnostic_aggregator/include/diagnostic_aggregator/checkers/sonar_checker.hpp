#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__SONAR_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__SONAR_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include "cargobot_msgs/msg/robot_status.hpp"

namespace diagnostic_aggregator
{

/**
 * @brief Sonar health checker
 * 
 * Data source: /robot_status (CAN-based, no individual topics)
 * 
 * Checks:
 * - Data available in /robot_status
 * - Timeout (>1s)
 * 
 * Tier: Back Sonar = CRITICAL (1), Others = IMPORTANT (2)
 */
class SonarChecker : public DeviceCheckerBase
{
public:
  enum Position {
    BACK,   // Critical - only sensor for reverse
    FRONT,  // Important - has LiDAR backup
    LEFT,   // Important - has LiDAR backup
    RIGHT   // Important - has LiDAR backup
  };
  
  SonarChecker(rclcpp::Node::SharedPtr node,
               const std::string& topic,
               Position position);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg);
  
  rclcpp::Subscription<cargobot_msgs::msg::RobotStatus>::SharedPtr sub_;
  std::string topic_;
  Position position_;
  
  const double TIMEOUT_SEC = 1.0;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__SONAR_CHECKER_HPP_
