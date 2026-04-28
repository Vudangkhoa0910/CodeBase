# Packages Overview

Bulldog01 ROS2 gồm **20+ packages** chia thành 5 nhóm chức năng.

---

## Nhóm 1 — Safety & Health Monitoring

| Package | Ngôn ngữ | Chức năng |
|---------|----------|-----------|
| [diagnostic_aggregator](safety_manager.md) | C++ | Thu thập sensor status → HealthStatus |
| [safety_manager](safety_manager.md) | Python | HealthStatus → SafetyStatus (E_STOP logic) |
| [safety](safety_manager.md) | Python | LiDAR/sonar obstacle detection + speed limit |

## Nhóm 2 — AI Navigation

| Package | Ngôn ngữ | Chức năng |
|---------|----------|-----------|
| [behaviour_cloning_ros2](behaviour_cloning.md) | Python | ONNX model: camera + map → steering |
| [lane_keep_assist](lane_keep_assist.md) | Python | Camera-based lane detection (lateral servo) |
| [route_planning](route_planning.md) | Python | GPS route trên OSM map |
| [sensor_fusion](sensor_fusion.md) | Python | EKF: GPS + IMU + odom → filtered position |

## Nhóm 3 — Control & Drive

| Package | Ngôn ngữ | Chức năng |
|---------|----------|-----------|
| [drive_source_manager](drive_source_manager.md) | Python | Priority FSM: RC > Tele > AI |
| [robot_management](drive_source_manager.md) | Python | Motion controller → /cmd_vel |
| [remote_control](drive_source_manager.md) | Python | RC hardware input node |

## Nhóm 4 — Sensors & Drivers

| Package | Ngôn ngữ | Chức năng |
|---------|----------|-----------|
| [imu_tl720d](imu.md) | Python | IMU TL720D CAN bus driver |
| [ldlidar_stl_ros2](ldlidar.md) | C++ | LiDAR LD19 driver |
| [ublox_gps](gps.md) | C++ | GPS Ublox F9P driver |
| [ntrip_client](gps.md) | Python | RTK correction feed |
| [gscam](gscam.md) | C++ | RTSP camera driver (container riêng) |
| [x_scout](x_scout.md) | C++ | AgileX Scout Mini CAN driver |

## Nhóm 5 — Communication & Infrastructure

| Package | Ngôn ngữ | Chức năng |
|---------|----------|-----------|
| [mqtt_bridge](mqtt_bridge.md) | Python | Web server ↔ ROS2 via MQTT |
| [pi_bridge](mqtt_bridge.md) | Python | Bridge với Raspberry Pi (LED, peripherals) |
| [cargobot_msgs](../architecture.md) | — | Custom ROS2 message definitions |
| [cargobot_ros2_base](../ops/build.md) | — | Launch files tổng hợp |
