#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__MOTOR_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__MOTOR_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include "cargobot_msgs/msg/robot_status.hpp"

namespace diagnostic_aggregator
{

/**
 * @brief Motor/Base health checker
 * 
 * Data source: /robot_status (CAN-based)
 * 
 * Checks:
 * - Serial port /dev/ttySCOUT exists
 * - Data available in /robot_status
 * - Timeout (>1s)
 * 
 * Tier: CRITICAL (1) - Cannot control robot without motor
 */
class MotorChecker : public DeviceCheckerBase
{
public:
  MotorChecker(rclcpp::Node::SharedPtr node,
               const std::string& topic,
               const std::string& serial_port);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg);
  
  rclcpp::Subscription<cargobot_msgs::msg::RobotStatus>::SharedPtr sub_;
  std::string topic_;
  std::string serial_port_;
  
  const double TIMEOUT_SEC = 1.0;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__MOTOR_CHECKER_HPP_
