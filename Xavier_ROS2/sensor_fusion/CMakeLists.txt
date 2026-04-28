cmake_minimum_required(VERSION 3.8)
project(sensor_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)  # ← Tương đương catkin_python_setup() trong ROS1
find_package(rclcpp REQUIRED)              # ← Tương đương roscpp trong ROS1
find_package(rclpy REQUIRED)               # ← Tương đương rospy trong ROS1
find_package(sensor_msgs REQUIRED)         # ← Giữ nguyên
find_package(nav_msgs REQUIRED)            # ← Giữ nguyên
find_package(geometry_msgs REQUIRED)       # ← Giữ nguyên
find_package(std_msgs REQUIRED)            # ← Giữ nguyên
find_package(tf2 REQUIRED)                 # ← Tương đương tf trong ROS1
find_package(tf2_ros REQUIRED)             # ← Tương đương tf trong ROS1
find_package(tf2_geometry_msgs REQUIRED)   # ← Tương đương tf trong ROS1

# System dependencies
find_package(Eigen3 REQUIRED)              # ← Giữ nguyên từ ROS1

###################################
## ament specific configuration ##
###################################
## The ament_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
# ament_package(
#   INCLUDE_DIRS include
#   LIBRARIES sensor_fusion_ros2
#   DEPENDS rclcpp rclpy sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs
#   #DEPENDS Eigen3 OpenCV
# )
# ament_package()  # ← Sẽ gọi ở cuối file

###########
## Build ##
###########

# Specify additional locations of header files
include_directories(
  include                                    # ← Giữ nguyên từ ROS1
  ${EIGEN3_INCLUDE_DIRS}                     # ← Giữ nguyên từ ROS1
  ${CMAKE_CURRENT_SOURCE_DIR}/include/GPS_Conversion  # ← Giữ nguyên từ ROS1
  ${rclcpp_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${nav_msgs_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
  ${tf2_geometry_msgs_INCLUDE_DIRS}
  # ${catkin_INCLUDE_DIRS}                   # ← Không cần trong ROS2 (tự động xử lý)
)

# Declare a C++ library
add_library(${PROJECT_NAME}                  # ← Giữ nguyên từ ROS1
  src/sensor_fusion.cpp
)

# Declare a C++ executable
add_executable(${PROJECT_NAME}_node src/sensor_fusion.cpp)  # ← Giữ nguyên từ ROS1

# Sensor fusion toggle GPS executable (Port from ROS1 bulldog01)
add_executable(sensor_fusion_toggle_gps_node src/sensor_fusion_toggle_gps.cpp)

# Add cmake target dependencies of the executable
ament_target_dependencies(${PROJECT_NAME}_node  # ← Thay thế add_dependencies() trong ROS1
  rclcpp
  rclpy
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

ament_target_dependencies(sensor_fusion_toggle_gps_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}                           # ← Thay thế ${catkin_LIBRARIES} trong ROS1
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

# Install Python scripts (ROS2 port from ROS1)
install(PROGRAMS
  scripts/sensor_fusion_4.py
  scripts/sensor_fusion_node.py
  scripts/gps_dist_diff.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}_node             # ← Giữ nguyên từ ROS1
  RUNTIME DESTINATION lib/${PROJECT_NAME}        # ← Tương đương ${CATKIN_PACKAGE_BIN_DESTINATION} trong ROS1
)

install(TARGETS sensor_fusion_toggle_gps_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}                  # ← Giữ nguyên từ ROS1
  ARCHIVE DESTINATION lib/${PROJECT_NAME}        # ← Tương đương ${CATKIN_PACKAGE_LIB_DESTINATION} trong ROS1
  LIBRARY DESTINATION lib/${PROJECT_NAME}        # ← Tương đương ${CATKIN_PACKAGE_LIB_DESTINATION} trong ROS1
  RUNTIME DESTINATION bin                        # ← Tương đương ${CATKIN_GLOBAL_BIN_DESTINATION} trong ROS1
)

install(DIRECTORY include/                       # ← Giữ nguyên từ ROS1
  DESTINATION include/${PROJECT_NAME}            # ← Tương đương ${CATKIN_PACKAGE_INCLUDE_DESTINATION} trong ROS1
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

install(DIRECTORY launch                         # ← Giữ nguyên từ ROS1
  DESTINATION share/${PROJECT_NAME}              # ← Tương đương ${CATKIN_PACKAGE_SHARE_DESTINATION} trong ROS1
)

ament_package()
