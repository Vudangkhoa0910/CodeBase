# Debug Commands

## Quick Diagnostics

```bash
# Tất cả nodes đang chạy
ros2 node list

# Tất cả topics
ros2 topic list

# Health pipeline
ros2 topic echo /health_status --once
ros2 topic echo /safety_status --once

# Topic frequency check
ros2 topic hz /lane_follow_cmd     # AI: cần > 5Hz
ros2 topic hz /scan/lidar2d/up     # LiDAR: cần ~10Hz
ros2 topic hz /imu/data_raw        # IMU: cần ~100Hz
ros2 topic hz /ekf/gps/filtered    # GPS: cần ~10Hz
```

## Safety Debug

```bash
# Xem health status + devices
ros2 topic echo /health_status

# Xem safety status + speed factor
ros2 topic echo /safety_status

# Test trigger E_STOP (sim LiDAR ERROR)
ros2 topic pub /health_status cargobot_msgs/msg/HealthStatus \
  "{status: 2, error_devices: ['LiDAR_Front_Up']}" --once

# Xem speed limit từ obstacle detection
ros2 topic echo /safety_limit_speed
```

## Navigation Debug

```bash
# GPS
ros2 topic echo /ublox/fix | grep "status"   # 2 = RTK fix
ros2 topic echo /ekf/gps/filtered

# Route planning
ros2 topic echo /map_status
ros2 topic echo /route_planner
ros2 topic echo /operation_state             # cần = 1 cho CRUISE

# AI output
ros2 topic echo /lane_follow_cmd
ros2 topic hz /lane_follow_cmd               # cần > 5Hz

# AI diagnostic (trong container)
python3 /bulldog01_ros2_ws/src/diagnose_ai.py
```

## Drive Source Debug

```bash
# Xem active source
ros2 topic echo /drive_source_state

# Xem final command đến motors
ros2 topic echo /cmd_vel

# Xem motion status
ros2 topic echo /motion_stt
```

## MQTT Debug

```bash
# Kiểm tra server command đến
ros2 topic echo /server_cmd

# Kiểm tra robot status đi ra
ros2 topic echo /robot_status

# Test gửi CRUISE command
ros2 topic pub /server_cmd cargobot_msgs/msg/ServerCommand \
  "{operation_mode: 1, server_cmd_state: 2, emb_map: 'map_name',
    waypoints_lat: [10.778123], waypoints_lon: [106.695678],
    speed_limit: 0.5}" --once
```

## Log Files

```bash
# Health status logs
ls /docker_volume/ros2_ws/logs/health_status/
cat /docker_volume/ros2_ws/logs/health_status/$(date +%d_%m_%Y)/*.csv

# ROS2 logs
~/.ros/log/latest/
```

## Useful Aliases (thêm vào ~/.bashrc trong container)

```bash
alias ros_health="ros2 topic echo /health_status"
alias ros_safety="ros2 topic echo /safety_status"
alias ros_cmd="ros2 topic echo /cmd_vel"
alias ros_gps="ros2 topic echo /ekf/gps/filtered"
alias ros_ai="ros2 topic hz /lane_follow_cmd"
```
