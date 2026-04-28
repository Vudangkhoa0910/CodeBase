# Modify by Tran Doan Manh

cmake_minimum_required(VERSION 3.8)
project(imu_tl720d)

# Find ament_cmake (ROS2 build system)
find_package(ament_cmake REQUIRED)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install scripts
# install(PROGRAMS
#  scripts/status_save
#  DESTINATION lib/${PROJECT_NAME}
#)

# Export package info (BẮT BUỘC trong ROS2)
ament_package()