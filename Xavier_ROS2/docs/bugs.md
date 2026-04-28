# Active Bugs

!!! danger "BUG #1 — CRITICAL (Chưa fix)"
    Route Planning không hoạt động với CRUISE mission từ web server.

---

## Bug #1 — cruise_state_manager

**Severity:** CRITICAL  
**File:** `robot_management/src/cruise_state_manager.cpp`  
**Symptom:** Gửi CRUISE command từ web server → robot không di chuyển, `cruise_state` stuck ở WAITING

### Root Cause

```cpp
// HIỆN TẠI (SAI):
if (operation_mode_cmd == 2)  // 2 = DEVELOPER, không phải CRUISE!

// ĐÚNG phải là:
if (operation_mode_cmd == 1)  // 1 = CRUISE
```

Constants định nghĩa trong code:
```python
DEACTIVATE = 0
CRUISE     = 1   # ← đúng giá trị
DEVELOPER  = 2
DELIVERY   = 3
```

### Impact

```mermaid
graph TD
    WEB[Web Server<br/>sends CRUISE command] --> MQTT
    MQTT[mqtt_bridge<br/>/server_cmd] --> OP[operation_mode_manager<br/>/operation_state = 1]
    OP --> CSM[cruise_state_manager<br/>checks == 2 (BUG)]
    CSM --> STUCK[cruise_state stuck WAITING<br/>route_planner không kích hoạt]
    STUCK --> STOP[Robot không di chuyển]
```

### Fix Steps

=== "1. Sửa file"
    ```bash
    # Trên Host Jetson
    vim /home/khoavd/docker_volume/bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp
    
    # Tìm hàm checkNewState()
    # Đổi:  if (operation_mode_cmd == 2)  →  if (operation_mode_cmd == 1)
    # Đổi:  else if (operation_mode_cmd == 1)  →  else if (operation_mode_cmd == 2)
    ```

=== "2. Rebuild"
    ```bash
    docker exec bulldog01_ros2 bash -c \
      "source /opt/ros/humble/setup.bash && \
       cd /bulldog01_ros2_ws && \
       colcon build --packages-select robot_management && \
       source install/setup.bash"
    ```

=== "3. Restart"
    ```bash
    docker restart bulldog01_ros2
    ```

=== "4. Verify"
    ```bash
    # Gửi test command
    ros2 topic pub /server_cmd cargobot_msgs/msg/ServerCommand \
      "{operation_mode: 1, server_cmd_state: 2}" --once
    
    # Theo dõi
    ros2 topic echo /operation_state   # phải = 1 (CRUISE)
    ros2 topic echo /cruise_state      # phải: WAITING→RECEIVED→ROUTE_AVAILABLE
    ros2 topic echo /route_planner     # phải: route_check=2
    ```

---

## Đã fix (không cần làm lại)

| Bug | Fix |
|-----|-----|
| GPS `/ekf/gps/filtered` không publish | Fixed: sensor_fusion config |
| `ox.nearest_nodes` cần scikit-learn | Fixed: Thay bằng scipy KDTree |
| Map path (ament package path) | Fixed: get_package_share_directory |
| IMU TL720D CAN bus interface param | Fixed: `interface='can0'` |
| IMU clock context error | Fixed: self.get_clock() |
| Safety false positives LiDAR | Fixed: Box filter tuned |
| LiDAR TF `lidar2d_up_link` | Fixed: x=0.355m, yaw=π/2 |
| MQTT robot ID hardcoded | Fixed: Read từ config |
| Navigation timer accumulation | Fixed: Fixed |
| `crr_location is None` guard | Fixed: Added |
| MAP=None silent failure | Fixed: Warning log + explicit route_check=1 |
