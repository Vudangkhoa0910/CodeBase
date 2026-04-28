# 🔄 STATE MACHINES

## Tổng quan luồng state

```
Web Server → MQTT → /server_cmd (ServerCommand)
    │
    ├─► operation_mode_manager → /operation_state
    │
    ├─► cruise_state_manager   → /cruise_state   ← ⚠️ CÓ BUG (xem file 05)
    │       Sub: /server_cmd, /route_planner, /operation_state
    │
    └─► route_planner_v2.py
            Sub: /server_cmd, /ekf/gps/filtered, /imu/data_raw, /odom
            Pub: /ap_cmd_vel, /route_planner
```

---

## 1. Drive Mode Manager

**File:** `src/robot_management/src/drive_mode_manager.cpp`  
**Pub:** `/drive_state` | **Sub:** `/rc_ch`, `/joystick_control`

```
DEACTIVATE (0)
  ├──► RC (1)       : RC Enable switch ON (ch4 > 1500)
  ├──► TELEOP (2)   : Joystick received
  └──► AUTOPILOT (3): AP command received

Reverse:
  RC → DEACTIVATE       : RC switch OFF
  TELEOP → DEACTIVATE   : timeout
  AUTOPILOT → DEACTIVATE: cancel / complete
```

## 2. Operation Mode Manager

**File:** `src/robot_management/src/operation_mode_manager.cpp`  
**Pub:** `/operation_state` | **Sub:** `/rc_ch`, `/server_cmd`

```
DEACTIVATE (0)
  ├──► CRUISE (1)   : server_cmd.operation_mode == 1 OR RC ch5 == cruise
  ├──► DEVELOPER(2) : RC only
  └──► DELIVERY (3) : server_cmd.operation_mode == 3 OR RC ch5 == delivery
```

**RC Channel Mapping:**
```python
EN_RC_CH   = 4   # Channel 5: Enable RC  (>1500 = ON)
OP_MOD_CH  = 5   # Channel 6: Operation mode
DELIV_CH   = 6   # Channel 7: Delivery toggle
CRUISE_CH  = 7   # Channel 8: Cruise toggle
```

## 3. Cruise State Manager ⚠️ BUG CHƯA FIX

**File:** `src/robot_management/src/cruise_state_manager.cpp`  
**Pub:** `/cruise_state` | **Sub:** `/server_cmd`, `/route_planner`, `/operation_state`

### State transitions (ĐÚNG — khi đã fix bug):
```
WAITING (1)
  ├──► RECEIVED (2)          : server_cmd_state == 2 (new waypoint)
  └──► (giữ nguyên)          : operation_mode != CRUISE

RECEIVED (2)
  ├──► ROUTE_AVAILABLE (3)   : route_check == 2 (available)
  └──► ROUTE_UNAVAILABLE(101): route_check == 1 (unavailable)

ROUTE_AVAILABLE (3)
  └──► CHECK_POINT_COMING(4) : destination==1 && moving_state==1

ROUTE_UNAVAILABLE (101)
  └──► ROUTE_AVAILABLE (3)   : route_check == 2 (map loaded, route found)

CHECK_POINT_COMING (4)
  └──► CHECK_POINT_ARRIVED(5): destination==1 && moving_state==2

CHECK_POINT_ARRIVED (5)
  └──► WAITING (1)           : auto reset, server_cmd_state=0
```

### BUG HIỆN TẠI (cruise_state_manager.cpp line ~155):
```cpp
// HIỆN TẠI (SAI):
if (operation_mode_cmd == 2)   // kiểm tra DEVELOPER thay vì CRUISE!
{
    // xử lý cruise state transitions
}
else if (operation_mode_cmd == 1)   // CRUISE → reset về WAITING (SAI!)
{
    new_cruise_state = CruiseState::WAITING;
}

// ĐÚNG PHẢI LÀ:
if (operation_mode_cmd == 1)   // CRUISE = 1
{
    // xử lý cruise state transitions
}
else if (operation_mode_cmd == 2)   // DEVELOPER = 2 → reset
{
    new_cruise_state = CruiseState::WAITING;
}
```

**CHÚ Ý**: Sau khi sửa C++ phải rebuild:
```bash
docker exec bulldog01_ros2 bash -c \
  "source /opt/ros/humble/setup.bash && cd /bulldog01_ros2_ws && \
   colcon build --packages-select robot_management && \
   source install/setup.bash"
docker restart bulldog01_ros2
```

## 4. Delivery State Manager

**File:** `src/robot_management/src/delivery_state_manager.cpp`

```
IDLE (0) → GOING_TO_PICKUP (1) → WAITING_AT_PICKUP (2)
         → GOING_TO_DELIVERY (3) → WAITING_AT_DELIVERY (4)
         → RETURNING (5) → COMPLETED (6)
Special: CANCELLED (7), ERROR (8)
```

## 5. Drive Source Manager (DSM)

**File:** `src/drive_source_manager/launch/dsm.launch.py`

```python
# Priority logic:
if drive_state == RC:       cmd = cmd_vel_rc
elif drive_state == TELEOP: cmd = cmd_vel_teleop
elif drive_state == AP:     cmd = ap_cmd_vel
else:                       cmd = zero_twist
```

## 6. Motion Control

**File:** `src/robot_management/src/motion_control.cpp`

```
/cmd_vel_raw (từ DSM)
  + /safety_limit_speed
    ↓
  linear.x  = clamp(raw.x,  -limit_backward, +limit_forward)
  angular.z = clamp(raw.z,  -limit_spin_right, +limit_spin_left)
    ↓
  /cmd_vel → x_scout → motors
```

---

## Luồng đầy đủ từ Web Server đến robot chạy

```
1. Web Server gửi MQTT:
   topic: bulldog01_5f899b_ros2/s2r/server_cmd
   msg:   operation_mode=1 (CRUISE), server_cmd_state=2, emb_map="map_name", waypoints=[...]

2. mqtt_bridge_node:
   → publish /server_cmd

3. operation_mode_manager:
   → /operation_state: CRUISE (1)

4. cruise_state_manager:
   [SAU KHI FIX] operation_mode_cmd==1 (CRUISE)
   → cruise_state: WAITING → RECEIVED

5. route_planner_v2.py:
   → nhận /server_cmd
   → load map OSM từ package share
   → checkRouteCruise(crr_location)
   → route_check = 2 (available)
   → publish /route_planner với route_check=2

6. cruise_state_manager:
   → cruise_state: RECEIVED → ROUTE_AVAILABLE

7. route_planner_v2.py:
   → cruiseMode(): điều hướng theo waypoints
   → publish /ap_cmd_vel

8. DSM → motion_control → /cmd_vel → x_scout → Motors chạy
```
