cmake_minimum_required(VERSION 3.8)
project(robot_management)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Include directories
include_directories(include)

# Add executables
add_executable(operation_mode_manager src/operation_mode_manager.cpp)
add_executable(delivery_state_manager src/delivery_state_manager.cpp)
add_executable(cruise_state_manager src/cruise_state_manager.cpp)
add_executable(drive_mode_manager src/drive_mode_manager.cpp)
add_executable(autopilot_manager src/autopilot_manager.cpp)
add_executable(robot_status src/robot_status.cpp)
add_executable(motion_control src/motion_control.cpp)
add_executable(motion_control_no_map src/motion_control_no_map.cpp)

# Dependencies
set(dependencies
  rclcpp
  std_msgs
  cargobot_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
)

# Target dependencies
ament_target_dependencies(operation_mode_manager ${dependencies})
ament_target_dependencies(delivery_state_manager ${dependencies})
ament_target_dependencies(cruise_state_manager ${dependencies})
ament_target_dependencies(drive_mode_manager ${dependencies})
ament_target_dependencies(autopilot_manager ${dependencies})
ament_target_dependencies(robot_status ${dependencies})
ament_target_dependencies(motion_control ${dependencies})
ament_target_dependencies(motion_control_no_map ${dependencies})

# Install targets
install(TARGETS
  operation_mode_manager
  delivery_state_manager
  cruise_state_manager
  drive_mode_manager
  autopilot_manager
  robot_status
  motion_control
  motion_control_no_map
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  scripts/motion_control_no_map.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
