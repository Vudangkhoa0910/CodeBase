/**
 * @file main.cpp
 * @author LDRobot (support@ldrobot.com)
 * @brief  main process App
 *         This code is only applicable to LDROBOT LiDAR LD06 products 
 * sold by Shenzhen LDROBOT Co., LTD    
 * @version 0.1
 * @date 2021-10-28
 *
 * @copyright Copyright (c) 2021  SHENZHEN LDROBOT CO., LTD. All rights
 * reserved.
 * Licensed under the MIT License (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License in the file LICENSE
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "ros2_api.h"
#include "ldlidar_driver.h"
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>
#include <sensor_msgs/msg/range.hpp>

void  ToLaserscanMessagePublish(ldlidar::Points2D& src, double lidar_spin_freq, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& lidarpub);

uint64_t GetSystemTimeStamp(void);

// Forward declarations for diagnostic callbacks
void checkLidarConnection(diagnostic_updater::DiagnosticStatusWrapper &stat);
void checkScanRate(diagnostic_updater::DiagnosticStatusWrapper &stat);
void checkDataQuality(diagnostic_updater::DiagnosticStatusWrapper &stat);

// Diagnostic globals
std::shared_ptr<diagnostic_updater::Updater> lidar_diagnostic_updater;
bool lidar_connected = false;
double last_scan_freq = 0.0;
int scan_timeout_count = 0;
int total_scans = 0;
rclcpp::Time last_scan_time;

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ldlidar_published"); // create a ROS2 Node
  std::string product_name;
	std::string topic_name;
	std::string port_name;
  int serial_port_baudrate;
  ldlidar::LDType type_name;
  LaserScanSetting setting;
	setting.frame_id = "base_laser";
  setting.laser_scan_dir = true;
  setting.enable_angle_crop_func = false;
  setting.angle_crop_min = 0.0;
  setting.angle_crop_max = 0.0;
  
  // declare ros2 param
  node->declare_parameter<std::string>("product_name", product_name);
  node->declare_parameter<std::string>("topic_name", topic_name);
  node->declare_parameter<std::string>("frame_id", setting.frame_id);
  node->declare_parameter<std::string>("port_name", port_name);
  node->declare_parameter<int>("port_baudrate", serial_port_baudrate);
  node->declare_parameter<bool>("laser_scan_dir", setting.laser_scan_dir);
  node->declare_parameter<bool>("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->declare_parameter<double>("angle_crop_min", setting.angle_crop_min);
  node->declare_parameter<double>("angle_crop_max", setting.angle_crop_max);
  
  // Sonar parameters for bulldog01
  node->declare_parameter<int>("num_sensor", 4);
  node->declare_parameter<bool>("enable_sonar", false);
  node->declare_parameter<std::string>("sonar_frame_back", "sonar_back");
  node->declare_parameter<std::string>("sonar_frame_left", "sonar_left");
  node->declare_parameter<std::string>("sonar_frame_right", "sonar_right");
  node->declare_parameter<std::string>("sonar_frame_front_down", "sonar_front_down");

  // get ros2 param
  node->get_parameter("product_name", product_name);
  node->get_parameter("topic_name", topic_name);
  node->get_parameter("frame_id", setting.frame_id);
  node->get_parameter("port_name", port_name);
  node->get_parameter("port_baudrate", serial_port_baudrate);
  node->get_parameter("laser_scan_dir", setting.laser_scan_dir);
  node->get_parameter("enable_angle_crop_func", setting.enable_angle_crop_func);
  node->get_parameter("angle_crop_min", setting.angle_crop_min);
  node->get_parameter("angle_crop_max", setting.angle_crop_max);
  
  // get sonar params
  int num_sensor = 4;
  bool enable_sonar = false;
  std::string sonar_frame_back, sonar_frame_left, sonar_frame_right, sonar_frame_front_down;
  node->get_parameter("num_sensor", num_sensor);
  node->get_parameter("enable_sonar", enable_sonar);
  node->get_parameter("sonar_frame_back", sonar_frame_back);
  node->get_parameter("sonar_frame_left", sonar_frame_left);
  node->get_parameter("sonar_frame_right", sonar_frame_right);
  node->get_parameter("sonar_frame_front_down", sonar_frame_front_down);

  ldlidar::LDLidarDriver* ldlidarnode = new ldlidar::LDLidarDriver();

  RCLCPP_INFO(node->get_logger(), "LDLiDAR SDK Pack Version is: %s", ldlidarnode->GetLidarSdkVersionNumber().c_str());
  RCLCPP_INFO(node->get_logger(), "<product_name>: %s", product_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<topic_name>: %s", topic_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<frame_id>: %s", setting.frame_id.c_str());
  RCLCPP_INFO(node->get_logger(), "<port_name>: %s", port_name.c_str());
  RCLCPP_INFO(node->get_logger(), "<port_baudrate>: %d", serial_port_baudrate);
  RCLCPP_INFO(node->get_logger(), "<laser_scan_dir>: %s", (setting.laser_scan_dir?"Counterclockwise":"Clockwise"));
  RCLCPP_INFO(node->get_logger(), "<enable_angle_crop_func>: %s", (setting.enable_angle_crop_func?"true":"false"));
  RCLCPP_INFO(node->get_logger(), "<angle_crop_min>: %f", setting.angle_crop_min);
  RCLCPP_INFO(node->get_logger(), "<angle_crop_max>: %f", setting.angle_crop_max);

  if (product_name == "LDLiDAR_LD06") {
    type_name = ldlidar::LDType::LD_06;
  } else if (product_name == "LDLiDAR_LD19") {
    type_name = ldlidar::LDType::LD_19;
  } else if (product_name == "LDLiDAR_STL27L") {
    type_name = ldlidar::LDType::STL_27L;
  } else {
    RCLCPP_ERROR(node->get_logger(), "Error, input <product_name> is illegal.");
    exit(EXIT_FAILURE);
  }

  ldlidarnode->RegisterGetTimestampFunctional(std::bind(&GetSystemTimeStamp)); 

  ldlidarnode->EnableFilterAlgorithnmProcess(true);

  if (ldlidarnode->Start(type_name, port_name, serial_port_baudrate, ldlidar::COMM_SERIAL_MODE)) {
    RCLCPP_INFO(node->get_logger(), "ldlidar node start is success");
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar node start is fail");
    exit(EXIT_FAILURE);
  }

  if (ldlidarnode->WaitLidarCommConnect(3000)) {
    RCLCPP_INFO(node->get_logger(), "ldlidar communication is normal.");
    lidar_connected = true;
  } else {
    RCLCPP_ERROR(node->get_logger(), "ldlidar communication is abnormal.");
    lidar_connected = false;
    exit(EXIT_FAILURE);
  }

  // Set sonar sensor number if enabled
  if (enable_sonar) {
    ldlidarnode->SetSensorNumber(static_cast<uint8_t>(num_sensor));
    RCLCPP_INFO(node->get_logger(), "Sonar enabled with %d sensors", num_sensor);
  }

  // Initialize diagnostic updater
  lidar_diagnostic_updater = std::make_shared<diagnostic_updater::Updater>(node);
  lidar_diagnostic_updater->setHardwareID(product_name);
  lidar_diagnostic_updater->add("LiDAR Connection", checkLidarConnection);
  lidar_diagnostic_updater->add("Scan Rate", checkScanRate);
  lidar_diagnostic_updater->add("Data Quality", checkDataQuality);
  
  last_scan_time = node->get_clock()->now();

  // create ldlidar data topic and publisher
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher = 
      node->create_publisher<sensor_msgs::msg::LaserScan>(topic_name, 10);
  
  // Create sonar publishers if enabled
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr sonar_pub_back;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr sonar_pub_left;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr sonar_pub_right;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr sonar_pub_front_down;
  
  if (enable_sonar) {
    sonar_pub_back = node->create_publisher<sensor_msgs::msg::Range>("/sonar/back", 10);
    sonar_pub_left = node->create_publisher<sensor_msgs::msg::Range>("/sonar/left", 10);
    sonar_pub_right = node->create_publisher<sensor_msgs::msg::Range>("/sonar/right", 10);
    sonar_pub_front_down = node->create_publisher<sensor_msgs::msg::Range>("/sonar/front_down", 10);
    RCLCPP_INFO(node->get_logger(), "Sonar publishers created: /sonar/back, /sonar/left, /sonar/right, /sonar/front_down");
  }
  
  // Sonar distance array
  float sonar_distances[12] = {0};
  std::string sonar_frames[4] = {sonar_frame_back, sonar_frame_left, sonar_frame_right, sonar_frame_front_down};
  
  rclcpp::WallRate r(10); //10hz

  ldlidar::Points2D laser_scan_points;
  double lidar_scan_freq;
  RCLCPP_INFO(node->get_logger(), "Publish topic message:ldlidar scan data.");
  
  // Timer for diagnostic updates
  auto last_diagnostic_time = node->get_clock()->now();
  
  while (rclcpp::ok()) {
    switch (ldlidarnode->GetLaserScanData(laser_scan_points, 1500)){
      case ldlidar::LidarStatus::NORMAL:
        ldlidarnode->GetLidarScanFreq(lidar_scan_freq);
        ToLaserscanMessagePublish(laser_scan_points, lidar_scan_freq, setting, node, publisher);
        
        // Update diagnostic info
        lidar_connected = true;
        last_scan_freq = lidar_scan_freq;
        scan_timeout_count = 0;
        total_scans++;
        last_scan_time = node->get_clock()->now();
        
        // Publish sonar data if enabled
        if (enable_sonar) {
          ldlidarnode->GetSonardis(sonar_distances, static_cast<uint8_t>(num_sensor));
          
          auto current_stamp = node->get_clock()->now();
          
          // Sonar back (id_0)
          sensor_msgs::msg::Range range_back;
          range_back.header.stamp = current_stamp;
          range_back.header.frame_id = sonar_frames[0];
          range_back.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
          range_back.field_of_view = 0.5236f;  // 30 degrees
          range_back.min_range = 0.02f;
          range_back.max_range = 4.5f;
          range_back.range = sonar_distances[0] / 1000.0f;  // mm to m
          sonar_pub_back->publish(range_back);
          
          // Sonar left (id_1)
          sensor_msgs::msg::Range range_left;
          range_left.header.stamp = current_stamp;
          range_left.header.frame_id = sonar_frames[1];
          range_left.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
          range_left.field_of_view = 0.5236f;
          range_left.min_range = 0.02f;
          range_left.max_range = 4.5f;
          range_left.range = sonar_distances[1] / 1000.0f;
          sonar_pub_left->publish(range_left);
          
          // Sonar right (id_2)
          sensor_msgs::msg::Range range_right;
          range_right.header.stamp = current_stamp;
          range_right.header.frame_id = sonar_frames[2];
          range_right.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
          range_right.field_of_view = 0.5236f;
          range_right.min_range = 0.02f;
          range_right.max_range = 4.5f;
          range_right.range = sonar_distances[2] / 1000.0f;
          sonar_pub_right->publish(range_right);
          
          // Sonar front_down (id_3)
          sensor_msgs::msg::Range range_front_down;
          range_front_down.header.stamp = current_stamp;
          range_front_down.header.frame_id = sonar_frames[3];
          range_front_down.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
          range_front_down.field_of_view = 0.5236f;
          range_front_down.min_range = 0.02f;
          range_front_down.max_range = 4.5f;
          range_front_down.range = sonar_distances[3] / 1000.0f;
          sonar_pub_front_down->publish(range_front_down);
        }
        break;
        
      case ldlidar::LidarStatus::DATA_TIME_OUT:
        RCLCPP_ERROR(node->get_logger(), "get ldlidar data is time out, please check your lidar device.");
        scan_timeout_count++;
        lidar_connected = false;
        break;
        
      case ldlidar::LidarStatus::DATA_WAIT:
        break;
        
      default:
        break;
    }
    
    // Update diagnostics at 1Hz
    auto current_time = node->get_clock()->now();
    if ((current_time - last_diagnostic_time).seconds() >= 1.0) {
      lidar_diagnostic_updater->force_update();
      last_diagnostic_time = current_time;
    }

    r.sleep();
  }

  ldlidarnode->Stop();

  delete ldlidarnode;
  ldlidarnode = nullptr;

  RCLCPP_INFO(node->get_logger(), "ldlidar_published is end");
  rclcpp::shutdown();

  return 0;
}

void  ToLaserscanMessagePublish(ldlidar::Points2D& src,  double lidar_spin_freq, LaserScanSetting& setting,
  rclcpp::Node::SharedPtr& node, rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& lidarpub) {
  float angle_min, angle_max, range_min, range_max, angle_increment;
  double scan_time;
  rclcpp::Time start_scan_time;
  static rclcpp::Time end_scan_time;
  static bool first_scan = true;

  start_scan_time = node->now();
  scan_time = (start_scan_time.seconds() - end_scan_time.seconds());

  if (first_scan) {
    first_scan = false;
    end_scan_time = start_scan_time;
    return;
  }
  // Adjust the parameters according to the demand
  angle_min = 0;
  angle_max = (2 * M_PI);
  range_min = 0.02;
  range_max = 25;
  int beam_size = static_cast<int>(src.size());
  angle_increment = (angle_max - angle_min) / (float)(beam_size -1);
  // Calculate the number of scanning points
  if (lidar_spin_freq > 0) {
    sensor_msgs::msg::LaserScan output;
    output.header.stamp = start_scan_time;
    output.header.frame_id = setting.frame_id;
    output.angle_min = angle_min;
    output.angle_max = angle_max;
    output.range_min = range_min;
    output.range_max = range_max;
    output.angle_increment = angle_increment;
    if (beam_size <= 1) {
      output.time_increment = 0;
    } else {
      output.time_increment = static_cast<float>(scan_time / (double)(beam_size - 1));
    }
    output.scan_time = scan_time;
    // First fill all the data with Nan
    output.ranges.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
    output.intensities.assign(beam_size, std::numeric_limits<float>::quiet_NaN());
    for (auto point : src) {
      float range = point.distance / 1000.f;  // distance unit transform to meters
      float intensity = point.intensity;      // laser receive intensity 
      float dir_angle = point.angle;

      if ((point.distance == 0) && (point.intensity == 0)) { // filter is handled to  0, Nan will be assigned variable.
        range = std::numeric_limits<float>::quiet_NaN(); 
        intensity = std::numeric_limits<float>::quiet_NaN();
      }

      if (setting.enable_angle_crop_func) { // Angle crop setting, Mask data within the set angle range
        if ((dir_angle >= setting.angle_crop_min) && (dir_angle <= setting.angle_crop_max)) {
          range = std::numeric_limits<float>::quiet_NaN();
          intensity = std::numeric_limits<float>::quiet_NaN();
        }
      }

      float angle = ANGLE_TO_RADIAN(dir_angle); // Lidar angle unit form degree transform to radian
      int index = static_cast<int>(ceil((angle - angle_min) / angle_increment));
      if (index < beam_size) {
        if (index < 0) {
          RCLCPP_ERROR(node->get_logger(), "error index: %d, beam_size: %d, angle: %f, output.angle_min: %f, output.angle_increment: %f", 
            index, beam_size, angle, angle_min, angle_increment);
        }

        if (setting.laser_scan_dir) {
          int index_anticlockwise = beam_size - index - 1;
          // If the current content is Nan, it is assigned directly
          if (std::isnan(output.ranges[index_anticlockwise])) {
            output.ranges[index_anticlockwise] = range;
          } else { // Otherwise, only when the distance is less than the current
                    //   value, it can be re assigned
            if (range < output.ranges[index_anticlockwise]) {
                output.ranges[index_anticlockwise] = range;
            }
          }
          output.intensities[index_anticlockwise] = intensity;
        } else {
          // If the current content is Nan, it is assigned directly
          if (std::isnan(output.ranges[index])) {
            output.ranges[index] = range;
          } else { // Otherwise, only when the distance is less than the current
                  //   value, it can be re assigned
            if (range < output.ranges[index]) {
              output.ranges[index] = range;
            }
          }
          output.intensities[index] = intensity;
        }
      }
    }
    lidarpub->publish(output);
    end_scan_time = start_scan_time;
  } 
}

uint64_t GetSystemTimeStamp(void) {
  std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds> tp = 
    std::chrono::time_point_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now());
  auto tmp = std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch());
  return ((uint64_t)tmp.count());
}

// Diagnostic callback functions
void checkLidarConnection(diagnostic_updater::DiagnosticStatusWrapper &stat) {
  if (lidar_connected && scan_timeout_count == 0) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "LiDAR connected");
    stat.add("Total scans", total_scans);
    stat.add("Scan frequency", last_scan_freq);
  } else if (scan_timeout_count > 0 && scan_timeout_count < 3) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "LiDAR occasional timeouts");
    stat.add("Timeout count", scan_timeout_count);
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "LIDAR_TIMEOUT");
    stat.add("Status", "LiDAR not responding");
    stat.add("Timeout count", scan_timeout_count);
  }
}

void checkScanRate(diagnostic_updater::DiagnosticStatusWrapper &stat) {
  if (last_scan_freq >= 8.0 && last_scan_freq <= 12.0) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Scan rate normal");
    stat.add("Frequency (Hz)", last_scan_freq);
  } else if (last_scan_freq >= 5.0) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Low scan rate");
    stat.add("Frequency (Hz)", last_scan_freq);
    stat.add("Expected", "8-12 Hz");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "LIDAR_OUT_OF_RANGE");
    stat.add("Frequency (Hz)", last_scan_freq);
    stat.add("Error", "Scan rate too low");
  }
}

void checkDataQuality(diagnostic_updater::DiagnosticStatusWrapper &stat) {
  if (total_scans > 0) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Data quality good");
    stat.add("Scans processed", total_scans);
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "No scans yet");
  }
}

/********************* (C) COPYRIGHT SHENZHEN LDROBOT CO., LTD *******END OF
 * FILE ********/