cmake_minimum_required(VERSION 3.8)
project(lane_keep_assist)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Build-system deps ──────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# ── Runtime deps (checked at build + install) ──────────────────────────────
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cargobot_msgs REQUIRED)

# ── Install the pure-Python library so scripts + tests can import it ──────
ament_python_install_package(${PROJECT_NAME})

# ── ROS 2 node entry points ────────────────────────────────────────────────
# Fake publishers + sim harness live in the sibling `lane_keep_assist_sim`
# package so production installs stay lean. See that package's README.
install(PROGRAMS
  scripts/lateral_servo_node.py    # EgoLanesLite + overlay → /lateral_servo_correction
  scripts/lka_fusion_node.py       # SUMTN raw + correction → /lane_follow_cmd
  scripts/lka_tui_node.py          # Live terminal dashboard for /lka_fusion_state
  scripts/record_lka_run.sh        # One-shot rosbag recorder for offline analysis
  DESTINATION lib/${PROJECT_NAME}
)

# ── Assets ─────────────────────────────────────────────────────────────────
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
  FILES_MATCHING PATTERN "*.launch.py"
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config/
  FILES_MATCHING PATTERN "*.yaml"
)

# EgoLanesLite weights + overlay PNG used by lateral_servo_node at runtime.
# Installed into share/ so the node can resolve them via
# get_package_share_directory() without an absolute path in yaml.
install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models/
  FILES_MATCHING PATTERN "*.onnx"
)

install(FILES bulldog_overlay.png
  DESTINATION share/${PROJECT_NAME}/
)

# ── Tests ──────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Pure-Python unit tests (no ROS runtime required).
  ament_add_pytest_test(fusion_unit test/test_fusion.py
    TIMEOUT 30
  )
  ament_add_pytest_test(servo_status_unit test/test_servo_status.py
    TIMEOUT 30
  )
  # End-to-end scenario tests — drive FusionState via the in-library
  # offline_runner. No WORKING_DIRECTORY hack needed.
  ament_add_pytest_test(scenarios test/test_scenarios.py
    TIMEOUT 60
  )
  ament_add_pytest_test(wire_unit test/test_wire.py
    TIMEOUT 30
  )
endif()

ament_package()
