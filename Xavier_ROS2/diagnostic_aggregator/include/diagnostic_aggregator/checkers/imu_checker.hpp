#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__IMU_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__IMU_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include <sensor_msgs/msg/imu.hpp>

namespace diagnostic_aggregator
{

/**
 * @brief IMU health checker
 * 
 * Checks:
 * - Serial port /dev/ttyIMU exists
 * - Data available
 * - Timeout (>2s, longer for non-critical)
 * 
 * Tier: OPTIONAL (3) - WARNING doesn't affect speed (NORMAL 100%)
 * 
 * Note: Simplified version without calibration check
 */
class ImuChecker : public DeviceCheckerBase
{
public:
  ImuChecker(rclcpp::Node::SharedPtr node,
             const std::string& topic,
             const std::string& serial_port);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
  std::string topic_;
  std::string serial_port_;
  
  const double TIMEOUT_SEC = 2.0;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__IMU_CHECKER_HPP_
