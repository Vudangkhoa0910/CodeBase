cmake_minimum_required(VERSION 3.8)
project(behaviour_cloning_ros2)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(cargobot_msgs REQUIRED)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/ai_model_multi_bgr.py
  scripts/ai_model_node.py
  scripts/ai_model_unified.py
  scripts/ai_model_test_bgr.py
  scripts/ai_model_test_bgr_rtsp.py
  scripts/ai_model_test_bgr_rtsp_nomap.py
  scripts/ai_model_no_map.py
  scripts/camera_reader_node.py
  scripts/offset_gui_v2.py
  scripts/offset_terminal.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install model files (if any default models)
install(DIRECTORY
  models/
  DESTINATION share/${PROJECT_NAME}/models
  OPTIONAL
)

# Install map files
install(DIRECTORY
  map/
  DESTINATION share/${PROJECT_NAME}/map
  OPTIONAL
)

# Install high_cmd_latent files
install(DIRECTORY
  high_cmd_latent/
  DESTINATION share/${PROJECT_NAME}/high_cmd_latent
  OPTIONAL
)

install(DIRECTORY
  high_cmd_latent_v2/
  DESTINATION share/${PROJECT_NAME}/high_cmd_latent_v2
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
