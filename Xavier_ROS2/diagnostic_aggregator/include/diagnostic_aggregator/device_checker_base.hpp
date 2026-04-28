#ifndef DIAGNOSTIC_AGGREGATOR__DEVICE_CHECKER_BASE_HPP_
#define DIAGNOSTIC_AGGREGATOR__DEVICE_CHECKER_BASE_HPP_

#include <string>
#include <fstream>
#include <rclcpp/rclcpp.hpp>

namespace diagnostic_aggregator
{

// Health status constants
enum HealthStatus {
  OK = 0,
  WARNING = 1,
  ERROR = 2
};

// Tier constants
enum Tier {
  CRITICAL = 1,    // ERROR → E_STOP
  IMPORTANT = 2,   // WARNING → DEGRADED 50%
  OPTIONAL = 3     // WARNING → NORMAL 100%
};

// Check result structure
struct CheckResult {
  HealthStatus status;
  std::string device_name;
  std::string message;
  
  CheckResult(HealthStatus s, const std::string& name, const std::string& msg)
    : status(s), device_name(name), message(msg) {}
};

/**
 * @brief Abstract base class for all device checkers
 * 
 * Each device checker must implement:
 * - check(): Perform health check and return result
 * - getTier(): Return the criticality tier
 * - getName(): Return device name
 */
class DeviceCheckerBase
{
public:
  explicit DeviceCheckerBase(rclcpp::Node::SharedPtr node)
    : node_(node), last_data_time_(node->now()) {}
  
  virtual ~DeviceCheckerBase() = default;
  
  // Must be implemented by derived classes
  virtual CheckResult check() = 0;
  virtual Tier getTier() const = 0;
  virtual std::string getName() const = 0;
  
protected:
  // Helper: Check if timeout occurred
  bool isTimeout(double timeout_sec) const {
    auto now = node_->now();
    auto elapsed = (now - last_data_time_).seconds();
    return elapsed > timeout_sec;
  }
  
  // Helper: Check if serial port exists
  bool serialPortExists(const std::string& port) const {
    std::ifstream file(port);
    return file.good();
  }
  
  rclcpp::Node::SharedPtr node_;
  rclcpp::Time last_data_time_;
  bool has_received_data_ = false;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__DEVICE_CHECKER_BASE_HPP_
