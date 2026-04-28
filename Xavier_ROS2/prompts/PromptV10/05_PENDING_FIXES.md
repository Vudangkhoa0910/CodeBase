# ⚠️ CÁC FIX ĐANG PENDING — ĐỌC KỸ TRƯỚC KHI LÀM VIỆC

> **Tất cả các bug dưới đây ĐÃ được xác định root cause.  
> Chưa được apply fix + rebuild vào container.**

---

## 🔴 BUG #1 — CRITICAL (Root Cause chính của "Route Unavailable")

### File: `src/robot_management/src/cruise_state_manager.cpp`

**Vấn đề**: `operation_mode_cmd == 2` được dùng để xử lý CRUISE transitions, nhưng `OperationState::CRUISE = 1` và `OperationState::DEVELOPER = 2`. Các giá trị bị đảo ngược → state machine không bao giờ xử lý CRUISE command từ server.

**Root cause**: Các giá trị số (1/2) bị swap trong logic điều kiện.

### Code hiện tại (SAI):

```cpp
// File: src/robot_management/src/cruise_state_manager.cpp
// Hàm checkNewState() — khoảng line 150+

int checkNewState()
{
    int new_cruise_state = cruise_state;
    int server_cmd_state = server_msg.server_cmd_state;
    int operation_mode_cmd = server_msg.operation_mode;   // 1=CRUISE, 2=DEVELOPER
    int route_check = route_planner_msg.route_check;
    int destination = route_planner_msg.destination;
    int moving_state = route_planner_msg.moving_state;

    if (operation_mode_cmd == 2)   // ← SAI! Đây là DEVELOPER, không phải CRUISE
    {
        switch (cruise_state)
        {
        case CruiseState::WAITING :
            if (server_cmd_state == 2) new_cruise_state = CruiseState::RECEIVED;
            break;
        case CruiseState::RECEIVED:
            if (route_check == 1) new_cruise_state = CruiseState::ROUTE_UNAVAILABLE;
            if (route_check == 2) new_cruise_state = CruiseState::ROUTE_AVAILABLE;
            break;
        // ...
        }
        if (server_callback_flag && server_cmd_state == 1)
        {
            new_cruise_state = CruiseState::WAITING;
            server_callback_flag = false;
        }
    }
    else if (operation_mode_cmd == 1)   // ← SAI! Đây là CRUISE nhưng lại reset về WAITING
    {
        new_cruise_state = CruiseState::WAITING;
        server_callback_flag = false;
    }
    return new_cruise_state;
}
```

### Fix cần thực hiện:

```cpp
// SỬA: đổi == 2 thành == 1, và == 1 thành == 2
if (operation_mode_cmd == 1)   // ← ĐÚNG: CRUISE = 1
{
    switch (cruise_state)
    {
    // ... (giữ nguyên nội dung bên trong)
    }
    if (server_callback_flag && server_cmd_state == 1)
    {
        new_cruise_state = CruiseState::WAITING;
        server_callback_flag = false;
    }
}
else if (operation_mode_cmd == 2)   // ← ĐÚNG: DEVELOPER = 2 → reset
{
    new_cruise_state = CruiseState::WAITING;
    server_callback_flag = false;
}
```

### Cách thực hiện fix:

```bash
# 1. Sửa file (trên host):
# /home/khoavd/docker_volume/bulldog01_ros2_ws/src/robot_management/src/cruise_state_manager.cpp

# 2. Rebuild trong container:
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && \
   cd /bulldog01_ros2_ws && \
   colcon build --packages-select robot_management && \
   source install/setup.bash"

# 3. Restart:
docker restart bulldog01_ros2

# 4. Verify:
docker exec -it bulldog01_ros2 bash -c \
  "source /bulldog01_ros2_ws/install/setup.bash && \
   ros2 topic echo /cruise_state"
```

---

## 🟡 BUG #2 — route_planner_v2.py: map_old logic

### File: `src/route_planning/scripts/route_planner_v2.py`

**Status**: Đã được fix trong code hiện tại (grep cho thấy `map_old` chỉ set bên trong success branch — line 277).

**Verify** bằng cách đọc `server_command_callback` function:
```bash
grep -n "map_old" /home/khoavd/docker_volume/bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py
```
→ Cần thấy `map_old` được set SAU block load thành công, KHÔNG phải ở cuối hàm vô điều kiện.

---

## 🟡 BUG #3 — route_planner_v2.py: silent MAP=None

### File: `src/route_planning/scripts/route_planner_v2.py`

**Status**: Đã được fix — `checkRouteCruise` và `checkRouteDelivery` đã có warning log và explicit `route_check=1` khi MAP chưa load.

**Verify**:
```bash
grep -n "WARN.*MAP\|if not MAP\|if MAP" \
  /home/khoavd/docker_volume/bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py
```

---

## 🟡 BUG #4 — route_planner_v2.py: crr_location None guard

### File: `src/route_planning/scripts/route_planner_v2.py`

**Status**: Đã được fix — `cruiseMode()` và `deliveryMode()` đã guard `crr_location is None`.

**Verify**:
```bash
grep -n "crr_location is None" \
  /home/khoavd/docker_volume/bulldog01_ros2_ws/src/route_planning/scripts/route_planner_v2.py
```

---

## 📋 CHECKLIST SAU KHI FIX BUG #1

Sau khi fix và rebuild `robot_management`, kiểm tra theo thứ tự:

```bash
# 1. Kiểm tra operation_state khi gửi server_cmd với operation_mode=1:
ros2 topic echo /operation_state

# 2. Kiểm tra cruise_state chuyển từ WAITING(1) → RECEIVED(2):
ros2 topic echo /cruise_state

# 3. Kiểm tra route_planner publish route_check=2:
ros2 topic echo /route_planner

# 4. Kiểm tra cruise_state chuyển RECEIVED → ROUTE_AVAILABLE(3):
ros2 topic echo /cruise_state

# 5. Kiểm tra robot bắt đầu di chuyển:
ros2 topic echo /ap_cmd_vel
ros2 topic echo /cmd_vel
```

### Gửi test command:
```bash
# Test gửi CRUISE command với waypoints (thay tên map và coords thực tế):
ros2 topic pub /server_cmd cargobot_msgs/msg/ServerCommand \
  "{operation_mode: 1, server_cmd_state: 2, emb_map: 'ten_ban_do',
    store_location: {x: 10.778123, y: 106.695678, z: 0.0},
    waypoints_lat: [10.778123], waypoints_lon: [106.695678],
    speed_limit: 0.5}" --once
```

---

## 🔵 Items đã hoàn thành (không cần làm lại)

| Hạng mục | Trạng thái |
|---------|-----------|
| cargobot_msgs rebuild trong container | ✅ Done (emb_map confirmed) |
| GPS topic `/ekf/gps/filtered` | ✅ Fixed |
| Map path: ament package path | ✅ Fixed |
| `ox.nearest_nodes` → scipy KDTree | ✅ Fixed |
| Navigation timer accumulation | ✅ Fixed |
| `calculate_high_cmd_grok` ported | ✅ Fixed |
| `update_location()` added | ✅ Fixed |
| IMU TL720D: launch files updated | ✅ Fixed |
| IMU TL720D: can.Bus() interface parameter | ✅ Fixed |
| IMU TL720D: clock context error | ✅ Fixed |
| IMU CAN0 receiving frames 0x585 | ✅ Confirmed working |
| Safety false positives | ✅ Fixed (previous sessions) |
| LiDAR TF lidar2d_up_link | ✅ Fixed (previous sessions) |
| MQTT ID hardcoded | ✅ Fixed (previous sessions) |
