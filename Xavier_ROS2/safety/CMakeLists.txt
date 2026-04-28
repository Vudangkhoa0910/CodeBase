cmake_minimum_required(VERSION 3.8)
project(safety)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)

# Install Python executables
install(PROGRAMS
  # Bulldog01 safety nodes - CHÍNH XÁC TỪ ROS1 (serial-based sonar)
  scripts/safety_bulldog01_ros2.py     # Main safety node (port từ ROS1 safety.py)
  scripts/laser_filtered_medfilt.py     # Median filter (port từ ROS1)
  scripts/laserscan_multi_merger.py     # Thay thế ira_laser_tools
  scripts/combined_static_tf.py         # Combined static TF (saves 70% CPU)
  
  # Legacy files (giữ để tham khảo)
  scripts/safety_bulldog01.py           # Old version
  scripts/sonar_serial_reader.py        # Standalone sonar reader (not used)
  scripts/k_safety_and_motion_control_only_lidar.py  # bulldog05 CAN-based (DO NOT USE for bulldog01)

  # AI nodes
  # NOTE: lateral_servo_node.py and lka_fusion_node.py moved to the
  # lane_keep_assist package (2026-04-22). Launch via:
  #   ros2 launch lane_keep_assist lka_with_ai.launch.py
  scripts/semantic_safety_node.py      # Semantic safety layer

  # Test utilities
  scripts/rc_fake_joystick.py
  scripts/test_direct_cmd_vel.py
  scripts/test_manual_cmd_vel.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
  FILES_MATCHING PATTERN "*.launch.py"
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config/
  FILES_MATCHING PATTERN "*.yaml"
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

ament_package() 