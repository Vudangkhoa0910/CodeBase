cmake_minimum_required(VERSION 3.8)
project(lane_keep_assist_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)
find_package(lane_keep_assist REQUIRED)

# ── Fake publisher nodes + recorder (scenario-driven) ──────────────────────
install(PROGRAMS
  scripts/sumtn_publisher_sim.py
  scripts/servo_publisher_sim.py
  scripts/fusion_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Launch files ───────────────────────────────────────────────────────────
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
  FILES_MATCHING PATTERN "*.launch.py"
)

ament_package()
