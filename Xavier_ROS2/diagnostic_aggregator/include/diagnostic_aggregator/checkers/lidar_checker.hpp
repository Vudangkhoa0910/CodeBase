#ifndef DIAGNOSTIC_AGGREGATOR__CHECKERS__LIDAR_CHECKER_HPP_
#define DIAGNOSTIC_AGGREGATOR__CHECKERS__LIDAR_CHECKER_HPP_

#include "diagnostic_aggregator/device_checker_base.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>

namespace diagnostic_aggregator
{

/**
 * @brief LiDAR health checker
 * 
 * Checks:
 * - Serial port existence
 * - Connection (topic data)
 * - Timeout (>1s)
 * - Scan rate (<5Hz = WARNING, disconnect/timeout = ERROR)
 * 
 * Tier: CRITICAL (1) for ERROR, IMPORTANT (2) for WARNING
 */
class LidarChecker : public DeviceCheckerBase
{
public:
  LidarChecker(rclcpp::Node::SharedPtr node, 
               const std::string& topic,
               const std::string& serial_port,
               const std::string& name);
  
  CheckResult check() override;
  Tier getTier() const override;
  std::string getName() const override;

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  double calculateHz();
  
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  std::string topic_;
  std::string serial_port_;
  std::string name_;
  
  rclcpp::Time last_scan_time_;
  int scan_count_ = 0;
  rclcpp::Time hz_calc_start_time_;
  
  const double TIMEOUT_SEC = 1.0;
  const double MIN_HZ = 5.0;
  const double HZ_CALC_WINDOW = 2.0;  // Calculate Hz over 2 seconds
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__CHECKERS__LIDAR_CHECKER_HPP_
