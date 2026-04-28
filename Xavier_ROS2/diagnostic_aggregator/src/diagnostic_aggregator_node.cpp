#include "diagnostic_aggregator/diagnostic_aggregator.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<diagnostic_aggregator::DiagnosticAggregator>();
  node->initialize();  // Initialize checkers after node is constructed
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
