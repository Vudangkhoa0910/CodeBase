#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__BATTERY_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__BATTERY_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include "cargobot_msgs/msg/robot_status.hpp"

namespace diagnostic_aggregator
{

/**
 * @brief Battery health checker
 * 
 * Data source: /robot_status → battery field
 * Voltage encoding: battery_voltage = 257 → 25.7V (divide by 10)
 * 
 * Checks:
 * - Data available
 * - Timeout (>5s, longer for non-critical)
 * - Voltage validity (>0)
 * - Voltage level (<22V = WARNING)
 * 
 * Tier: IMPORTANT (2) - WARNING causes DEGRADED 50%
 */
class BatteryChecker : public DeviceCheckerBase
{
public:
  BatteryChecker(rclcpp::Node::SharedPtr node, const std::string& topic);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg);
  
  rclcpp::Subscription<cargobot_msgs::msg::RobotStatus>::SharedPtr sub_;
  std::string topic_;
  
  uint16_t battery_voltage_ = 0;
  uint8_t battery_percent_ = 0;
  
  const double TIMEOUT_SEC = 5.0;  // Longer timeout for battery
  const double MIN_VOLTAGE = 22.0;  // Volts
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__BATTERY_CHECKER_HPP_
