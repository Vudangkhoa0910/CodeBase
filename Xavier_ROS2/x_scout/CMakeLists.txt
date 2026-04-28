cmake_minimum_required(VERSION 3.8)
project(x_scout)

find_package(ament_cmake REQUIRED)
find_package(ament_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  # console_scripts already handle install, but this allows direct ros2 run too
  x_scout/x_scout_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
