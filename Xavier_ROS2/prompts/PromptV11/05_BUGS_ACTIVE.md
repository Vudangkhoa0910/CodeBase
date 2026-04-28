# 05 — Active Bugs

> Đọc file này TRƯỚC khi fix bất kỳ bug nào liên quan đến route planning.

## 🔴 BUG #1 — CRITICAL — Route Unavailable (CHƯA FIX)

**File:** `robot_management/src/cruise_state_manager.cpp`
**Symptom:** Web server gửi CRUISE command → robot không di chuyển, cruise_state stuck ở WAITING

**Root Cause:**
```cpp
// SAI (hiện tại):
if (operation_mode_cmd == 2)  // 2=DEVELOPER, không phải CRUISE

// ĐÚNG (cần sửa):
if (operation_mode_cmd == 1)  // 1=CRUISE
```

**Fix:**
```bash
# 1. Sửa file (host):
# /home/khoavd/docker_volume/bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp
# Đổi: operation_mode_cmd == 2  →  operation_mode_cmd == 1  (CRUISE block)
# Đổi: operation_mode_cmd == 1  →  operation_mode_cmd == 2  (reset/else block)

# 2. Rebuild:
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && cd /bulldog01_ros2_ws && \
   colcon build --packages-select robot_management && source install/setup.bash"

# 3. Restart:
docker restart bulldog01_ros2
```

**Verify sau fix:**
```bash
ros2 topic echo /cruise_state   # Phải thấy WAITING→RECEIVED→ROUTE_AVAILABLE
ros2 topic echo /operation_state  # Phải thấy CRUISE=1
```

---

## ✅ Bugs đã fix (không cần làm lại)

| Bug | Status |
|-----|--------|
| GPS topic `/ekf/gps/filtered` not publishing | ✅ Fixed |
| `ox.nearest_nodes` scikit-learn dependency | ✅ Fixed → scipy KDTree |
| Map path (ament package path) | ✅ Fixed |
| `calculate_high_cmd_grok` ported ROS1→ROS2 | ✅ Fixed |
| IMU TL720D CAN bus interface param | ✅ Fixed |
| IMU clock context error | ✅ Fixed |
| Safety false positives LiDAR | ✅ Fixed |
| LiDAR TF lidar2d_up_link | ✅ Fixed |
| MQTT robot ID hardcoded | ✅ Fixed |
| Navigation timer accumulation | ✅ Fixed |
| `crr_location is None` guard | ✅ Fixed |
| MAP=None silent failure | ✅ Fixed |
