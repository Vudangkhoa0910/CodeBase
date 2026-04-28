# Bulldog01 — ROS2 Robot Codebase (Xavier NX)

> AI: Đọc file này TRƯỚC TIÊN. Chỉ load thêm file khác khi làm việc với package cụ thể.

## System Summary
- **Robot**: Bulldog01 — giao hàng tự động ngoài trời (AgileX Scout Mini)
- **Compute**: Jetson Xavier NX | Ubuntu 20.04 | ROS2 Humble
- **Container**: `bulldog01_ros2` | workspace: `/bulldog01_ros2_ws`
- **Host volume**: `/home/khoavd/docker_volume/bulldog01_ros2_ws/`
- **Robot ID**: `bulldog01_5f899b_ros2` | MQTT broker: `103.81.84.43:1883`

## Build & Run
```bash
# Vào container
docker exec -it bulldog01_ros2 bash

# Build
colcon build --symlink-install
source install/setup.bash

# Launch (auto khi container start)
ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py
```

## Hardware
| Device | Interface | Topic ra |
|--------|-----------|----------|
| AgileX Scout Mini | CAN `/dev/can0` | `/odom`, `/cmd_vel` |
| IMU TL720D | CAN `/dev/can0` ID=0x585 | `/imu/data_raw` |
| GPS Ublox F9P (RTK) | USB/Serial | `/ublox/fix` |
| LiDAR LD19 (front) | `/dev/ttySENSOR_HUB` 1Mbps | `/scan/lidar2d/up` |
| Sonar ×8 | `/dev/ttySENSOR_HUB` 1Mbps | `/sonar/back`, `/sonar/left`, `/sonar/right`... |
| Camera (RTSP) | Network | `/camera_front/camera/image_raw/compressed` |

## Data Flow Tổng Quan
```
Sensors → diagnostic_aggregator → /health_status
                                        ↓
                              safety_manager → /safety_status
                                        ↓
                           [operation_mode_manager] → /operation_state
                           [drive_source_manager]  → /drive_source_state
                                        ↓
                            robot_management (motion_control) → /cmd_vel
                                        ↓
                                x_scout (CAN) → Motors
```

## Package Index — Đọc CLAUDE.md trong package khi cần chi tiết

| Package | Chức năng | Topics chính |
|---------|-----------|--------------|
| `diagnostic_aggregator` | C++ node — thu thập status sensors → HealthStatus | `→ /health_status` |
| `safety_manager` | Python — Health→Safety state machine | `/health_status → /safety_status` |
| `safety` | Python — LiDAR/sonar obstacle detection + speed limits | `→ /safety_limit_speed` |
| `drive_source_manager` | Python — Quản lý nguồn điều khiển (AI/RC/Tele) | `→ /drive_source_state` |
| `robot_management` | Python — Motion controller, nhận cmd từ DSM | `→ /cmd_vel`, `→ /motion_stt` |
| `route_planning` | Python — GPS route planning (OSM map) | `/ekf/gps/filtered → /map_status, /route_planner` |
| `lane_keep_assist` | Python — Camera-based lane detection | `→ /lane_follow_cmd_raw` |
| `behaviour_cloning_ros2` | Python — ONNX AI model inference | `→ /lane_follow_cmd` |
| `sensor_fusion` | Python — EKF fuse GPS + IMU + odom | `→ /ekf/gps/filtered, /ekf/odometry/filtered` |
| `mqtt_bridge` | Python — Web server ↔ ROS2 bridge | `MQTT → /server_cmd`, `/robot_status → MQTT` |
| `imu_tl720d` | Python — IMU CAN driver | `→ /imu/data_raw` |
| `ldlidar_stl_ros2` | C++ — LiDAR driver | `→ /scan/lidar2d/up` |
| `gscam` | C++ — RTSP camera driver (container riêng: `gscam_front`) | `→ /camera_front/camera/image_raw/compressed` |
| `x_scout` | C++ — Scout Mini CAN driver | `/cmd_vel → Motors`, `→ /odom` |
| `cargobot_msgs` | Custom message definitions (dùng bởi tất cả packages) | — |
| `cargobot_ros2_base` | Launch files tổng hợp | — |
| `ntrip_client` | RTK correction feed cho GPS | `→ /rtcm` |
| `remote_control` | RC receiver node | `→ /remote_control` |
| `pi_bridge` | Bridge với Raspberry Pi (LED, peripherals) | MQTT local |
| `collect_map_gps` | Thu thập GPS data để tạo bản đồ | — |

## Custom Messages Quan Trọng (cargobot_msgs)
| Message | Fields chính |
|---------|-------------|
| `HealthStatus` | `status(0=HEALTHY,1=WARNING,2=ERROR)`, `warning_devices[]`, `error_devices[]`, `timeout_devices[]` |
| `SafetyStatus` | `status(0=INIT,1=NORMAL,2=DEGRADED,4=E_STOP)`, `can_drive`, `can_auto`, `max_speed_factor` |
| `DriveSourceState` | drive mode hiện tại + cmd_vel từ source đang active |
| `LaneFollowing` | `angular_vel`, `linear_vel`, `confidence`, `route_available` |
| `RoutePlanningNew` | route status, waypoints, distance to target |
| `ServerCommand` | lệnh từ web server: `operation_mode`, `delivery_state`, waypoints |

## Nguyên Tắc Làm Việc
- NEVER commit secrets, API keys
- NEVER push thẳng lên main — dùng feature/xxx branch
- Tất cả node Python: thêm `os.environ['OMP_NUM_THREADS'] = '1'` đầu file (performance)
- Docker container mới cần `--network=host` để dùng DDS topics
- Logs health: `/docker_volume/ros2_ws/logs/health_status/DD_MM_YYYY/HH_MM_SS.csv`
- CLAUDE.md chi tiết cho từng package: đọc `<package>/CLAUDE.md`
- Architecture đầy đủ + Mermaid diagrams: đọc `ARCHITECTURE.md`
- Task-specific deep dives: đọc `prompts/PromptV11/00_INDEX.md`

## Known Issues (Active)
- `cruise_state_manager.cpp`: dùng `operation_mode_cmd == 2` cho CRUISE nhưng CRUISE=1 → route planning không trigger
- Route check luôn = 1 trong một số điều kiện → cần debug route_planner_v2.py
