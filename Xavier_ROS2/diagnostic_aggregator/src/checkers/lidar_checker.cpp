#include "diagnostic_aggregator/checkers/lidar_checker.hpp"

namespace diagnostic_aggregator
{

LidarChecker::LidarChecker(rclcpp::Node::SharedPtr node,
                           const std::string& topic,
                           const std::string& serial_port,
                           const std::string& name)
  : DeviceCheckerBase(node), topic_(topic), serial_port_(serial_port), name_(name)
{
  sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    topic_, 10,
    std::bind(&LidarChecker::scanCallback, this, std::placeholders::_1));
  
  hz_calc_start_time_ = node_->now();
  last_scan_time_ = node_->now();
}

void LidarChecker::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  (void)msg;  // Unused
  last_data_time_ = node_->now();
  last_scan_time_ = last_data_time_;
  has_received_data_ = true;
  scan_count_++;
}

double LidarChecker::calculateHz()
{
  auto now = node_->now();
  auto elapsed = (now - hz_calc_start_time_).seconds();
  
  if (elapsed >= HZ_CALC_WINDOW) {
    double hz = scan_count_ / elapsed;
    scan_count_ = 0;
    hz_calc_start_time_ = now;
    return hz;
  }
  
  // Not enough data yet
  return 10.0;  // Assume OK initially
}

CheckResult LidarChecker::check()
{
  // 1. Check serial port
  if (!serialPortExists(serial_port_)) {
    return CheckResult(ERROR, name_, "Serial port not found: " + serial_port_);
  }
  
  // 2. Check if we've received any data
  if (!has_received_data_) {
    return CheckResult(ERROR, name_, "No data received");
  }
  
  // 3. Check timeout (>1s)
  if (isTimeout(TIMEOUT_SEC)) {
    return CheckResult(ERROR, name_, "Timeout >1s");
  }
  
  // 4. Check scan rate
  double hz = calculateHz();
  if (hz < MIN_HZ) {
    return CheckResult(WARNING, name_, "Low scan rate: " + std::to_string(hz) + " Hz");
  }
  
  return CheckResult(OK, name_, "OK");
}

Tier LidarChecker::getTier() const
{
  // ERROR → CRITICAL (1), WARNING → IMPORTANT (2)
  // We return CRITICAL as baseline, aggregator will handle WARNING as IMPORTANT
  return CRITICAL;
}

std::string LidarChecker::getName() const
{
  return name_;
}

} // namespace diagnostic_aggregator
