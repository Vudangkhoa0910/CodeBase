cmake_minimum_required(VERSION 3.8)
project(cargobot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ApControl.msg"
  "msg/BaseStatus.msg"
  "msg/BatteryStatus.msg"
  "msg/CollectData.msg"
  "msg/Contermet.msg"
  "msg/CruiseState.msg"
  "msg/DeliveryState.msg"
  "msg/DriveState.msg"
  "msg/DriveSourceState.msg"
  "msg/GlobalPath.msg"
  "msg/JoystickControl.msg"
  "msg/LaneFollowing.msg"
  "msg/LedMatrixCmd.msg"
  "msg/LedMatrixStatus.msg"
  "msg/LedStripCmd.msg"
  "msg/LedStripStatus.msg"
  "msg/LidCmd.msg"
  "msg/LidStatus.msg"
  "msg/Listnode.msg"
  "msg/MapStatus.msg"
  "msg/MotionControl.msg"
  "msg/MotionStatus.msg"
  "msg/Node.msg"
  "msg/OperationState.msg"
  "msg/RCIn.msg"
  "msg/RemoteControl.msg"
  "msg/RobotStatus.msg"
  "msg/RoutePlanning.msg"
  "msg/RoutePlanningNew.msg"
  "msg/Safety.msg"
  "msg/ScoutDriverState.msg"
  "msg/ScoutLightState.msg"
  "msg/ScoutMotorState.msg"
  "msg/ScoutStatus.msg"
  "msg/ServerCommand.msg"
  "msg/SimStatus.msg"
  "msg/Status.msg"
  "msg/SupervisorCommand.msg"
  "msg/TempXavier.msg"
  "msg/HealthStatus.msg"
  "msg/SafetyStatus.msg"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs diagnostic_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
