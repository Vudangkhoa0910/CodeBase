# 🏗️ KIẾN TRÚC HỆ THỐNG

## Safety Pipeline

```
/dev/ttySENSOR_HUB (1Mbps)
  │
  └─[ldlidar_stl_ros2_node / sensor_hub_node]
      ├── /scan/lidar2d/up   (frame: lidar2d_up_link)
      └── /sonar/back, left, right, front_down

TF: base_link → lidar2d_up_link: x=0.355m, yaw=+90° (1.5708 rad)
    (published bởi tf_lidar_up trong ld19_sensor_hub_bulldog01.launch.py)

/scan/lidar2d/up + /sonar/*
  └─[laserscan_multi_merger]
      Box filter tự thân robot: x[-0.05, 0.71], y[-0.4, 0.4] (base_link frame)
      Output: /scan_multi (360°, angle_inc=0.0175)

/scan_multi
  └─[laser_filtered_medfilt]  kernel=5
      Output: /filtered/laser_scan/topic

/filtered/laser_scan/topic + /sonar/* + /odom
  └─[safety_bulldog01_ros2]
      Output: /safety_limit_speed (cargobot_msgs/Safety)
```

## Motion Pipeline

```
[remote_control]     → /cmd_vel_rc
[route_planner/AP]   → /ap_cmd_vel
         │
   [drive_source_manager]  Priority: RC > Teleop > Autopilot
         │ /cmd_vel_raw
   [motion_control]  — áp dụng /safety_limit_speed limits
         │ /cmd_vel
   [x_scout]  → Scout Mini CAN motors
```

## Navigation Pipeline

```
/dev/can0 (1Mbps)
  └─[imu_tl720d / imu_node.py]
      ID=0x585: angle(yaw/pitch/roll) + accel(x/y/z) + gyro(x/y/z)
      Output: /imu/data_raw (sensor_msgs/Imu)

/ublox/fix (raw GPS)
  └─[sensor_fusion / robot_localization EKF]
      Input: /imu/data_raw + /ublox/fix + /odom
      Output: /ekf/gps/filtered (NavSatFix)

/ekf/gps/filtered + /imu/data_raw + /odom
  └─[route_planning / route_planner_v2.py]
      Input: /server_cmd (waypoints + map)
      Output: /ap_cmd_vel + /route_planner (RoutePlanningNew)
```

---

## ROS2 Topics Quan Trọng

| Topic | Type | Publisher | Mô tả |
|-------|------|-----------|-------|
| `/scan/lidar2d/up` | LaserScan | sensor_hub_node | Raw LiDAR |
| `/scan_multi` | LaserScan | laserscan_multi_merger | Merged 360° |
| `/filtered/laser_scan/topic` | LaserScan | laser_filtered_medfilt | Filtered |
| `/safety_limit_speed` | Safety | safety | Speed limits |
| `/cmd_vel` | Twist | motion_control | Final motor cmd |
| `/odom` | Odometry | x_scout | Wheel odometry |
| `/imu/data_raw` | Imu | imu_tl720d | IMU raw data |
| `/ublox/fix` | NavSatFix | ublox_f9p | Raw GPS |
| `/ekf/gps/filtered` | NavSatFix | sensor_fusion | EKF-fused GPS |
| `/server_cmd` | ServerCommand | mqtt_bridge | Web server → robot |
| `/route_planner` | RoutePlanningNew | route_planning | Route status |
| `/cruise_state` | CruiseState | cruise_state_manager | Cruise FSM state |
| `/operation_state` | OperationState | operation_mode_manager | Op mode |
| `/drive_state` | DriveState | drive_mode_manager | Drive mode |
| `/robot_status` | RobotStatus | robot_status | Robot → server |

---

## Custom Messages (cargobot_msgs)

### ServerCommand.msg
```yaml
uint8 cmd_type              # 0=none,1=new_route,2=pause,3=resume,4=cancel,5=return
float64[] waypoints_lat
float64[] waypoints_lon
float64[] waypoints_heading
string[] waypoints_name
float32 speed_limit
uint8 route_id
bool enable_route_change
float32 enable_route_change_direct
float32 width
uint8 operation_mode        # ← line 51: 0=DEACTIVATE,1=CRUISE,2=DEVELOPER,3=DELIVERY
uint8 server_cmd_state      # ← line 57: 0=no_cmd,1=cancel,2=new_waypoint
geometry_msgs/Vector3 store_location   # ← line 69
geometry_msgs/Vector3 customer_location
string emb_map              # ← line 75: tên thư mục bản đồ OSM
string description
```

### OperationState.msg
```yaml
uint8 DEACTIVATE = 0
uint8 CRUISE     = 1
uint8 DEVELOPER  = 2
uint8 DELIVERY   = 3
uint8 operation_mode_state
```

### CruiseState.msg
```yaml
uint8 WAITING           = 1
uint8 RECEIVED          = 2
uint8 ROUTE_AVAILABLE   = 3
uint8 CHECK_POINT_COMING   = 4
uint8 CHECK_POINT_ARRIVED  = 5
uint8 ROUTE_UNAVAILABLE = 101
uint8 cruise_state_monitor
```

### Safety.msg
```yaml
float32 limit_forward_speed
float32 limit_backward_speed
float32 limit_spin_left_speed
float32 limit_spin_right_speed
float32 sensor_front
float32 sensor_back
float32 sensor_left
float32 sensor_right
```

### RoutePlanningNew.msg
```yaml
uint8 route_check       # 0=init, 1=unavailable, 2=available
uint8 destination       # 0=none, 1=going_to_dest
uint8 moving_state      # 0=idle, 1=moving, 2=arrived
float32 distance_to_waypoint
uint8[] path
```

---

## IMU TL720D — CAN Protocol

```python
# File: src/imu_tl720d/imu_tl720d/imu_node.py
# CAN interface: /dev/can0 @ 1000000 bps
# Frame ID: 0x585

# Bring up CAN interface:
# ip link set can0 type can bitrate 1000000
# ip link set can0 up

# Data format (8 bytes):
# bytes[0:2] → yaw   (int16, big-endian, /100.0 → degrees)
# bytes[2:4] → pitch (int16, /100.0)
# bytes[4:6] → roll  (int16, /100.0)
# bytes[6]   → accel x (int8, /10.0 → m/s²)
# bytes[7]   → accel y (int8, /10.0)
# OR based on frame byte layout in driver

# Key fix: interface='socketcan' (NOT bustype='socketcan')
import can
bus = can.interface.Bus(channel='can0', interface='socketcan', bitrate=1000000)
```

---

## MQTT Bridge

```python
# File: src/mqtt_bridge/src/mqtt_bridge/mqtt_bridge_node_bulldog.py

# MAC ID HARDCODED (không tự detect):
self.mac_id = "5f899b_ros2"
# → full ID: bulldog01_5f899b_ros2

# Subscribe: bulldog01_5f899b_ros2/s2r/server_cmd → publish /server_cmd
# Publish:   /robot_status → bulldog01_5f899b_ros2/r2s/robot_status
#            /routed_map   → bulldog01_5f899b_ros2/r2s/routed_map
```
