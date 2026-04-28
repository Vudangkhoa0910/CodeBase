cmake_minimum_required(VERSION 3.8)
project(diagnostic_aggregator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)

# Include directories
include_directories(include)

# Build executable
add_executable(diagnostic_aggregator_node
  src/diagnostic_aggregator_node.cpp
  src/diagnostic_aggregator.cpp
  src/checkers/lidar_checker.cpp
  src/checkers/sonar_checker.cpp
  src/checkers/motor_checker.cpp
  src/checkers/battery_checker.cpp
  src/checkers/imu_checker.cpp
  src/checkers/gps_checker.cpp
)

ament_target_dependencies(diagnostic_aggregator_node
  rclcpp
  std_msgs
  sensor_msgs
  cargobot_msgs
)

# Install targets
install(TARGETS
  diagnostic_aggregator_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install include directory
install(DIRECTORY include/
  DESTINATION include
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
