#include "diagnostic_aggregator/diagnostic_aggregator.hpp"
#include "diagnostic_aggregator/checkers/lidar_checker.hpp"
#include "diagnostic_aggregator/checkers/sonar_checker.hpp"
#include "diagnostic_aggregator/checkers/motor_checker.hpp"
#include "diagnostic_aggregator/checkers/battery_checker.hpp"
#include "diagnostic_aggregator/checkers/imu_checker.hpp"
#include "diagnostic_aggregator/checkers/gps_checker.hpp"
#include <fstream>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <ctime>

namespace diagnostic_aggregator
{

DiagnosticAggregator::DiagnosticAggregator()
  : Node("diagnostic_aggregator_node")
{
  RCLCPP_INFO(this->get_logger(), "Initializing Diagnostic Aggregator...");
  
  // Create publisher
  health_pub_ = this->create_publisher<cargobot_msgs::msg::HealthStatus>(
    "/health_status", 10);
  
  // Create timer (10Hz)
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&DiagnosticAggregator::timerCallback, this));
  
  // Open CSV log file with organized directory structure
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);
  struct tm* tm_info = std::localtime(&time_t);
  
  // Create directory structure: logs/health_status/DD_MM_YYYY/
  char date_dir[32];
  strftime(date_dir, sizeof(date_dir), "%d_%m_%Y", tm_info);
  std::string log_dir = "/docker_volume/ros2_ws/logs/health_status/" + std::string(date_dir);
  
  // Create directories (mkdir -p equivalent)
  std::string mkdir_cmd = "mkdir -p " + log_dir;
  int ret = system(mkdir_cmd.c_str());
  if (ret != 0) {
    RCLCPP_WARN(this->get_logger(), "Failed to create directory: %s", log_dir.c_str());
  }
  
  // Create filename: HH_MM_SS.csv
  char time_str[32];
  strftime(time_str, sizeof(time_str), "%H_%M_%S", tm_info);
  std::stringstream ss;
  ss << log_dir << "/" << time_str << ".csv";
  
  csv_file_.open(ss.str(), std::ios::out);
  
  if (csv_file_.is_open()) {
    // Write CSV header
    csv_file_ << "timestamp,status,total,healthy,warning,error,timeout,"
              << "error_devices,warning_devices,timeout_devices\n";
    csv_file_.flush();
    RCLCPP_INFO(this->get_logger(), "CSV logging to: %s", ss.str().c_str());
  } else {
    RCLCPP_WARN(this->get_logger(), "Failed to open CSV file: %s", ss.str().c_str());
  }
  
  RCLCPP_INFO(this->get_logger(), "Diagnostic Aggregator initialized successfully");
}

DiagnosticAggregator::~DiagnosticAggregator()
{
  if (csv_file_.is_open()) {
    csv_file_.close();
  }
}

void DiagnosticAggregator::initialize()
{
  // Register all device checkers
  // LiDAR x2 (Tier 1 ERROR, Tier 2 WARNING)
  checkers_.push_back(std::make_shared<LidarChecker>(
    this->shared_from_this(), "/lidar2D_front_up", "/dev/ttyLIDAR_FRONT_UP", "LiDAR_Front_Up"));
  checkers_.push_back(std::make_shared<LidarChecker>(
    this->shared_from_this(), "/lidar2D_front_left", "/dev/ttyLIDAR_FRONT_LEFT", "LiDAR_Front_Left"));
  
  // Sonar x4 (Back=Tier 1, Others=Tier 2)
  checkers_.push_back(std::make_shared<SonarChecker>(
    this->shared_from_this(), "/robot_status", SonarChecker::BACK));
  checkers_.push_back(std::make_shared<SonarChecker>(
    this->shared_from_this(), "/robot_status", SonarChecker::FRONT));
  checkers_.push_back(std::make_shared<SonarChecker>(
    this->shared_from_this(), "/robot_status", SonarChecker::LEFT));
  checkers_.push_back(std::make_shared<SonarChecker>(
    this->shared_from_this(), "/robot_status", SonarChecker::RIGHT));
  
  // Motor (Tier 1)
  checkers_.push_back(std::make_shared<MotorChecker>(
    this->shared_from_this(), "/robot_status", "/dev/ttySCOUT"));
  
  // Battery (Tier 2)
  checkers_.push_back(std::make_shared<BatteryChecker>(
    this->shared_from_this(), "/robot_status"));
  
  // IMU (Tier 3)
  checkers_.push_back(std::make_shared<ImuChecker>(
    this->shared_from_this(), "/imu/data", "/dev/ttyIMU"));
  
  // GPS (Tier 3)
  checkers_.push_back(std::make_shared<GpsChecker>(
    this->shared_from_this(), "/robot_status"));
  
  RCLCPP_INFO(this->get_logger(), "Registered %zu device checkers", checkers_.size());
}

void DiagnosticAggregator::timerCallback()
{
  aggregateResults();
  health_pub_->publish(health_status_);
  
  // Log to CSV
  logToCSV();
  
  // Log status changes
  static uint8_t last_status = 255;
  if (health_status_.status != last_status) {
    logStatusChange();
    last_status = health_status_.status;
  }
}

void DiagnosticAggregator::aggregateResults()
{
  // Reset counts
  health_status_.total_modules = checkers_.size();
  health_status_.healthy_count = 0;
  health_status_.warning_count = 0;
  health_status_.error_count = 0;
  health_status_.timeout_count = 0;
  
  health_status_.error_devices.clear();
  health_status_.warning_devices.clear();
  health_status_.timeout_devices.clear();
  
  // Cascade logic: Check Tier 1 → Tier 2 → Tier 3
  bool has_tier1_error = false;
  bool has_tier2_warning = false;
  bool has_tier3_warning = false;
  
  // Check all devices
  for (const auto& checker : checkers_) {
    CheckResult result = checker->check();
    Tier tier = checker->getTier();
    
    // Count by status
    if (result.status == OK) {
      health_status_.healthy_count++;
    } else if (result.status == WARNING) {
      health_status_.warning_count++;
      health_status_.warning_devices.push_back(result.device_name);
      
      // Log WARNING details
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "[%s] WARNING: %s (Tier %d)", 
        result.device_name.c_str(), result.message.c_str(), static_cast<int>(tier));
      
      // Track tier for cascade
      if (tier == IMPORTANT) {
        has_tier2_warning = true;
      } else if (tier == OPTIONAL) {
        has_tier3_warning = true;
      }
    } else if (result.status == ERROR) {
      health_status_.error_count++;
      health_status_.error_devices.push_back(result.device_name);
      
      // Log ERROR details
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "[%s] ERROR: %s (Tier %d)", 
        result.device_name.c_str(), result.message.c_str(), static_cast<int>(tier));
      
      // Check if timeout-related error
      if (result.message.find("Timeout") != std::string::npos ||
          result.message.find("timeout") != std::string::npos) {
        health_status_.timeout_count++;
        health_status_.timeout_devices.push_back(result.device_name);
      }
      
      // Track Tier 1 error
      if (tier == CRITICAL) {
        has_tier1_error = true;
      }
    }
  }
  
  // Cascade logic: ERROR > Tier 2 WARNING > Tier 3 WARNING > HEALTHY
  if (has_tier1_error) {
    health_status_.status = 2;  // ERROR
  } else if (has_tier2_warning) {
    health_status_.status = 1;  // WARNING (Tier 2)
  } else if (has_tier3_warning) {
    health_status_.status = 1;  // WARNING (Tier 3, but doesn't affect safety)
  } else {
    health_status_.status = 0;  // HEALTHY
  }
  
  // Set header
  health_status_.header.stamp = this->now();
  health_status_.header.frame_id = "diagnostic_aggregator";
}

void DiagnosticAggregator::logStatusChange()
{
  const char* status_name[] = {"HEALTHY", "WARNING", "ERROR"};
  
  RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════");
  RCLCPP_INFO(this->get_logger(), "Health Status Changed: %s", 
    status_name[health_status_.status]);
  RCLCPP_INFO(this->get_logger(), "  Total: %d | Healthy: %d | Warning: %d | Error: %d | Timeout: %d",
    health_status_.total_modules,
    health_status_.healthy_count,
    health_status_.warning_count,
    health_status_.error_count,
    health_status_.timeout_count);
  
  if (!health_status_.error_devices.empty()) {
    std::string error_list;
    for (const auto& dev : health_status_.error_devices) {
      error_list += dev + ", ";
    }
    error_list = error_list.substr(0, error_list.size() - 2);
    RCLCPP_INFO(this->get_logger(), "  ERROR Devices: %s", error_list.c_str());
  }
  
  if (!health_status_.warning_devices.empty()) {
    std::string warn_list;
    for (const auto& dev : health_status_.warning_devices) {
      warn_list += dev + ", ";
    }
    warn_list = warn_list.substr(0, warn_list.size() - 2);
    RCLCPP_INFO(this->get_logger(), "  WARNING Devices: %s", warn_list.c_str());
  }
  
  RCLCPP_INFO(this->get_logger(), "═══════════════════════════════════════════════════════════");
}

void DiagnosticAggregator::logToCSV()
{
  if (!csv_file_.is_open()) return;
  
  // Get timestamp and convert to Vietnam time (GMT+7)
  auto stamp = health_status_.header.stamp;
  double unix_timestamp = stamp.sec + stamp.nanosec * 1e-9;
  
  // Add 7 hours (25200 seconds) for Vietnam timezone (GMT+7)
  time_t timestamp_vn = static_cast<time_t>(unix_timestamp) + 25200;
  struct tm* tm_info = gmtime(&timestamp_vn);
  
  char time_str[64];  // Increased buffer size for safety
  snprintf(time_str, sizeof(time_str), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
           tm_info->tm_year + 1900, tm_info->tm_mon + 1, tm_info->tm_mday,
           tm_info->tm_hour, tm_info->tm_min, tm_info->tm_sec,
           static_cast<int>((unix_timestamp - static_cast<time_t>(unix_timestamp)) * 1000));
  
  // Build device lists (pipe-separated)
  std::string error_devs, warn_devs, timeout_devs;
  for (size_t i = 0; i < health_status_.error_devices.size(); ++i) {
    error_devs += health_status_.error_devices[i];
    if (i < health_status_.error_devices.size() - 1) error_devs += "|";
  }
  for (size_t i = 0; i < health_status_.warning_devices.size(); ++i) {
    warn_devs += health_status_.warning_devices[i];
    if (i < health_status_.warning_devices.size() - 1) warn_devs += "|";
  }
  for (size_t i = 0; i < health_status_.timeout_devices.size(); ++i) {
    timeout_devs += health_status_.timeout_devices[i];
    if (i < health_status_.timeout_devices.size() - 1) timeout_devs += "|";
  }
  
  // Write CSV row with Vietnam time
  csv_file_ << time_str << ","
            << static_cast<int>(health_status_.status) << ","
            << static_cast<int>(health_status_.total_modules) << ","
            << static_cast<int>(health_status_.healthy_count) << ","
            << static_cast<int>(health_status_.warning_count) << ","
            << static_cast<int>(health_status_.error_count) << ","
            << static_cast<int>(health_status_.timeout_count) << ","
            << error_devs << ","
            << warn_devs << ","
            << timeout_devs << "\n";
  
  csv_file_.flush();
}

} // namespace diagnostic_aggregator
