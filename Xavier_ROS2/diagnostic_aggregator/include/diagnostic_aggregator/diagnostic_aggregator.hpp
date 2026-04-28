#ifndef DIAGNOSTIC_AGGREGATOR__DIAGNOSTIC_AGGREGATOR_HPP_
#define DIAGNOSTIC_AGGREGATOR__DIAGNOSTIC_AGGREGATOR_HPP_

#include <memory>
#include <vector>
#include <fstream>
#include <rclcpp/rclcpp.hpp>
#include "cargobot_msgs/msg/health_status.hpp"
#include "diagnostic_aggregator/device_checker_base.hpp"

namespace diagnostic_aggregator
{

/**
 * @brief Main diagnostic aggregator node
 * 
 * Responsibilities:
 * - Register all device checkers
 * - Call check() on each checker at 10Hz
 * - Aggregate results using tier-based cascade logic
 * - Publish /health_status message
 */
class DiagnosticAggregator : public rclcpp::Node
{
public:
  DiagnosticAggregator();
  ~DiagnosticAggregator();
  void initialize();  // Must be called after construction

private:
  void timerCallback();
  void aggregateResults();
  void logStatusChange();
  void logToCSV();
  
  // Device checkers
  std::vector<std::shared_ptr<DeviceCheckerBase>> checkers_;
  
  // Publisher
  rclcpp::Publisher<cargobot_msgs::msg::HealthStatus>::SharedPtr health_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  // Aggregated results
  cargobot_msgs::msg::HealthStatus health_status_;
  
  // CSV logging
  std::ofstream csv_file_;
};

} // namespace diagnostic_aggregator

#endif // DIAGNOSTIC_AGGREGATOR__DIAGNOSTIC_AGGREGATOR_HPP_
