cmake_minimum_required(VERSION 3.8)
project(ros2_imu_bno08x_pkg)

# compiler flags
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)

# include the header files
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/bno08x
  ${CMAKE_CURRENT_SOURCE_DIR}/include/sh2
  ${CMAKE_CURRENT_SOURCE_DIR}/include/serial_linux
)
# include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# declare the source files
file(GLOB  SH2 ${CMAKE_CURRENT_SOURCE_DIR}/src/sh2/*.c)
file(GLOB  SERIAL ${CMAKE_CURRENT_SOURCE_DIR}/src/serial_linux/*.cpp)
file(GLOB  BNO08X ${CMAKE_CURRENT_SOURCE_DIR}/src/bno08x/*.cpp)

# declare the executable
add_executable(ros2_imu_bno08x_node src/ros2_imu_bno08x_node.cpp ${SH2} ${SERIAL} ${BNO08X})
ament_target_dependencies(ros2_imu_bno08x_node rclcpp sensor_msgs std_msgs diagnostic_msgs diagnostic_updater)
target_include_directories(ros2_imu_bno08x_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# install the executable
install(TARGETS ros2_imu_bno08x_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include/
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
)

# build testing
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

# call ament package
ament_package()
