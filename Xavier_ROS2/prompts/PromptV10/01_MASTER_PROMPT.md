# 🤖 BULLDOG01 ROS2 — Master Prompt for AI Assistants

> **Version:** 10.0 | **Date:** March 4, 2026

---

## 🎯 MỤC ĐÍCH

Bạn là AI coding assistant đang làm việc trên dự án **Bulldog01 ROS2** — một robot giao hàng tự động chạy ngoài trời. Đọc toàn bộ PromptV10 trước khi thực hiện bất kỳ thay đổi nào.

---

## 📋 TỔNG QUAN DỰ ÁN

**Bulldog01** là robot giao hàng tự động chạy trên nền tảng ROS2 Humble, nhận lệnh từ web server qua MQTT, tự điều hướng trên bản đồ OSM.

### Hardware

| Thành phần | Chi tiết |
|-----------|---------|
| Base platform | AgileX Scout Mini (4-wheel differential drive) |
| Compute | NVIDIA Jetson Xavier NX (Ubuntu 20.04) |
| IMU | **TL720D** (CAN bus, ID=0x585) — **ĐÃ THAY THẾ** BNO08x |
| GPS | Ublox F9P (RTK) → `/ekf/gps/filtered` (sau EKF) |
| LiDAR | LD19 (phía trước, frame `lidar2d_up_link`) |
| Sonar | 8 sensors: back, left, right, front_down, front_upL/R, front_downL/R |
| Communication | MQTT over 4G/WiFi → broker `103.81.84.43:1883` |
| Serial | SENSOR_HUB `/dev/ttySENSOR_HUB` @ 1Mbps (LiDAR + sonar) |
| CAN | `/dev/can0` @ 1000000 bps (IMU TL720D) |

### Robot Identity

```yaml
Container name: bulldog01_ros2
MAC ID (cố định, không tự detect): 5f899b_ros2
Full robot ID: bulldog01_5f899b_ros2
MQTT Broker: 103.81.84.43:1883
MQTT s2r topic: bulldog01_5f899b_ros2/s2r/server_cmd
MQTT r2s topic: bulldog01_5f899b_ros2/r2s/robot_status
```

---

## 🏗️ MÔI TRƯỜNG

### Docker Setup

```
Host OS: Ubuntu 20.04 (Jetson Xavier NX)
Container: bulldog01_ros2
  ├── Base image: ROS2 Humble
  ├── Workspace: /bulldog01_ros2_ws
  │              ↕ volume mount
  │              /home/khoavd/docker_volume/bulldog01_ros2_ws/
  └── Auto-start: docker start → ./start.sh
                  → ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py
```

### Vào container

```bash
docker exec -it bulldog01_ros2 bash
source /bulldog01_ros2_ws/install/setup.bash
```

### Build System

```bash
# Python scripts dùng --symlink-install → KHÔNG cần rebuild khi sửa .py
# Chỉ rebuild khi: sửa C++, thêm file mới, sửa CMakeLists/package.xml

# Rebuild một package:
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && cd /bulldog01_ros2_ws && \
   colcon build --packages-select <package_name> --symlink-install && \
   source install/setup.bash"

# Restart sau rebuild:
docker restart bulldog01_ros2
```

---

## 📁 WORKSPACE STRUCTURE

```
/home/khoavd/docker_volume/bulldog01_ros2_ws/src/
├── cargobot_ros2_base/
│   └── launch/
│       ├── bulldog01_embedded_only.launch.py  ← MAIN LAUNCH (thực tế)
│       └── bulldog01_delivery.launch.py
│
├── safety/
│   └── scripts/
│       ├── safety_bulldog01_ros2.py           ← Safety node
│       ├── laserscan_multi_merger.py           ← LaserScan merger
│       └── laser_filtered_medfilt.py           ← Median filter
│
├── ldlidar_stl_ros2/
│   └── launch/ld19_sensor_hub_bulldog01.launch.py  ← LiDAR + Sonar + TF
│
├── cargobot_msgs/                              ← Custom messages (C++)
│   └── msg/  ← ServerCommand, Safety, RobotStatus, OperationState, CruiseState...
│
├── robot_management/                           ← State machines (C++)
│   └── src/
│       ├── cruise_state_manager.cpp            ← ⚠️ CÓ BUG (xem file 05)
│       ├── drive_mode_manager.cpp
│       ├── operation_mode_manager.cpp
│       ├── delivery_state_manager.cpp
│       ├── motion_control.cpp
│       └── robot_status.cpp
│
├── route_planning/                             ← Route planning (Python)
│   └── scripts/
│       └── route_planner_v2.py                ← ⭐ FILE CHÍNH (1323 dòng)
│
├── sensor_fusion/                              ← EKF: GPS + IMU → /ekf/gps/filtered
├── mqtt_bridge/                                ← MQTT ↔ ROS2
│   └── src/mqtt_bridge/mqtt_bridge_node_bulldog.py
├── imu_tl720d/                                 ← IMU TL720D driver (CAN)
│   └── imu_tl720d/imu_node.py
├── remote_control/                             ← RC + joystick
├── x_scout/                                    ← Scout Mini CAN driver
└── cargobot_description/
    └── urdf/robot_description.urdf
```

---

## 📌 NGUYÊN TẮC LÀM VIỆC

1. **Tham chiếu ROS1 khi cần**: `/home/khoavd/docker_volume/bulldog01_ros1/bulldog01/catkin_ws/src/dev/`
2. **Python files**: dùng symlink-install → sửa file xong restart node là đủ
3. **C++ files**: phải rebuild package sau khi sửa
4. **Không** comment silently `pass` các exception quan trọng
5. **Luôn** kiểm tra topic output sau thay đổi bằng `ros2 topic echo`
6. **GPS topic đúng**: `/ekf/gps/filtered` (NavSatFix), KHÔNG phải `/ublox/fix` hay `/fix`
7. **IMU**: TL720D qua CAN0 (`/dev/can0`), không phải BNO08x qua I2C
