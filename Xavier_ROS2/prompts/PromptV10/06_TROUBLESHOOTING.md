# 🔧 TROUBLESHOOTING & DEBUG COMMANDS

## Quick Access

```bash
# Vào container:
docker exec -it bulldog01_ros2 bash
source /bulldog01_ros2_ws/install/setup.bash

# Xem tất cả topics:
ros2 topic list

# Xem node list:
ros2 node list
```

---

## Debug Checklist — "Route Unavailable"

```bash
# Step 1: GPS OK?
ros2 topic echo /ekf/gps/filtered --once
# → phải có latitude/longitude hợp lệ (không phải 0.0)

# Step 2: IMU OK?
ros2 topic echo /imu/data_raw --once
# → phải có angular_velocity và linear_acceleration

# Step 3: Operation mode đúng chưa?
ros2 topic echo /operation_state
# → operation_mode_state phải là 1 (CRUISE) sau khi gửi server_cmd

# Step 4: Cruise state chuyển đúng chưa?
ros2 topic echo /cruise_state
# → WAITING(1) → RECEIVED(2) → ROUTE_AVAILABLE(3) nếu route OK
# → Nếu mãi là WAITING → Bug #1 chưa fix (operation_mode_cmd swap)

# Step 5: Route planner chạy chưa?
ros2 topic echo /route_planner
# → route_check phải là 2 khi map loaded và route found
# → Nếu route_check=1 mãi → MAP không load được hoặc route không tìm được
```

---

## Debug Checklist — Safety

```bash
# LiDAR raw data:
ros2 topic echo /scan/lidar2d/up --once

# Merged scan:
ros2 topic echo /scan_multi --once
ros2 topic hz /scan_multi

# TF check (PHẢI tồn tại):
ros2 run tf2_ros tf2_echo base_link lidar2d_up_link

# Safety output:
ros2 topic echo /safety_limit_speed

# Sonar:
ros2 topic echo /sonar/back --once
```

---

## Debug Checklist — IMU TL720D

```bash
# Check CAN interface trên HOST (không phải trong container):
ip link show can0
# → phải là UP

# Bring up nếu chưa:
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

# Monitor CAN frames (trên host):
candump can0
# → phải thấy ID=585 xuất hiện liên tục

# IMU data trong container:
ros2 topic echo /imu/data_raw
ros2 topic hz /imu/data_raw
# → phải ~100Hz
```

---

## Debug Checklist — GPS

```bash
# Raw GPS:
ros2 topic echo /ublox/fix --once
# → status.status >= 0 nghĩa là có fix

# EKF-fused GPS:
ros2 topic echo /ekf/gps/filtered --once
# → đây là gì route_planner dùng

# Nếu không có GPS thật, dùng fake_gps:
# File: /home/khoavd/docker_volume/bulldog01_ros2_ws/fake_gps.py
# Publish 100Hz đến cả /ublox/fix và /ekf/gps/filtered
```

---

## Rebuild Commands

```bash
# Python (symlink-install): KHÔNG cần rebuild, chỉ restart
docker restart bulldog01_ros2

# C++ (sau khi sửa .cpp / .hpp):
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && \
   cd /bulldog01_ros2_ws && \
   colcon build --packages-select <package_name> && \
   source install/setup.bash"
docker restart bulldog01_ros2

# Rebuild nhiều packages:
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && \
   cd /bulldog01_ros2_ws && \
   colcon build --packages-select robot_management route_planning && \
   source install/setup.bash"
docker restart bulldog01_ros2

# cargobot_msgs (phải build trước nếu thay đổi .msg):
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && \
   cd /bulldog01_ros2_ws && \
   colcon build --packages-select cargobot_msgs && \
   source install/setup.bash"
```

---

## Known Bugs & Fixes

| # | Triệu chứng | Nguyên nhân | Fix |
|---|------------|-------------|-----|
| 1 | Route Unavailable mãi | `cruise_state_manager.cpp` operation_mode swap (1↔2) | Xem file 05_PENDING_FIXES.md |
| 2 | Safety dừng ngẫu nhiên | `laser_angle_min = math.pi` hardcoded | Đọc từ `msg.angle_min` |
| 3 | LiDAR không detect | TF `lidar2d_up_link` không tồn tại | Thêm tf_lidar_up vào launch |
| 4 | Robot không nhận lệnh | MQTT mac_id sai | Hardcode `5f899b_ros2` |
| 5 | `ox.nearest_nodes` crash | Cần scikit-learn | Dùng `scipy.spatial.cKDTree` |
| 6 | Map không tải được | Path hardcoded `/~/robot_ws/...` | `get_package_share_directory` |
| 7 | IMU crash | `can.Bus(bustype=...)` sai param | `interface='socketcan'` |
| 8 | GPS topic nhầm | Dùng `/ublox/fix` thay `/ekf/gps/filtered` | Fix topic |

---

## Launch Files

```bash
# Main launch (realworld):
ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py

# Delivery launch:
ros2 launch cargobot_ros2_base bulldog01_delivery.launch.py

# Thủ công chạy route planner:
ros2 run route_planning route_planner_v2.py
```

---

## File Locations

| Mô tả | Path (host) |
|-------|-------------|
| Route planner | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py` |
| Cruise state manager | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp` |
| Safety node | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/safety/scripts/safety_bulldog01_ros2.py` |
| LaserScan merger | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/safety/scripts/laserscan_multi_merger.py` |
| MQTT bridge | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/mqtt_bridge/src/mqtt_bridge/mqtt_bridge_node_bulldog.py` |
| IMU driver | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/imu_tl720d/imu_tl720d/imu_node.py` |
| Main launch | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/cargobot_ros2_base/launch/bulldog01_embedded_only.launch.py` |
| LiDAR launch | `/home/khoavd/docker_volume/bulldog01_ros2_ws/src/ldlidar_stl_ros2/launch/ld19_sensor_hub_bulldog01.launch.py` |
| Fake GPS | `/home/khoavd/docker_volume/bulldog01_ros2_ws/fake_gps.py` |
| ROS1 reference | `/home/khoavd/docker_volume/bulldog01_ros1/bulldog01/catkin_ws/src/dev/` |

---

## Symlink-install Explained

```bash
# Install dir trỏ trực tiếp đến src:
ls -la /bulldog01_ros2_ws/install/route_planning/lib/route_planning/
# route_planner_v2.py → /bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py

# Vì vậy: sửa file trên HOST, restart container là chạy code mới ngay
# KHÔNG cần docker cp, KHÔNG cần rebuild Python files
```
