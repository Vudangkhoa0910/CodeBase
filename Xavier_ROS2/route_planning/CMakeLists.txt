cmake_minimum_required(VERSION 3.8)
project(route_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Include directories
include_directories(include)

# Install Python scripts as executable nodes
install(PROGRAMS
  scripts/route_planner_v2.py
  scripts/routed_map_publisher.py
  scripts/routed_map_publisher_old.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install other resources
install(DIRECTORY
  launch
  osm
  map
  DESTINATION share/${PROJECT_NAME}/
)

ament_package() 