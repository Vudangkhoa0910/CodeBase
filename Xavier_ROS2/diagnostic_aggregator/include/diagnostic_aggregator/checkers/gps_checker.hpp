#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__GPS_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__GPS_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include "cargobot_msgs/msg/robot_status.hpp"

namespace diagnostic_aggregator
{

/**
 * @brief GPS health checker
 * 
 * Data source: /robot_status → gps field
 * 
 * Checks:
 * - Data available
 * - Timeout (>5s)
 * - Fix status (status < 0 = NO_FIX)
 * 
 * Tier: OPTIONAL (3) - WARNING doesn't affect speed (has SLAM backup)
 * 
 * Note: Simplified version without accuracy/coordinate checks
 */
class GpsChecker : public DeviceCheckerBase
{
public:
  GpsChecker(rclcpp::Node::SharedPtr node, const std::string& topic);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void robotStatusCallback(const cargobot_msgs::msg::RobotStatus::SharedPtr msg);
  
  rclcpp::Subscription<cargobot_msgs::msg::RobotStatus>::SharedPtr sub_;
  std::string topic_;
  
  int16_t gps_fix_status_ = -1;
  
  const double TIMEOUT_SEC = 5.0;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__GPS_CHECKER_HPP_
