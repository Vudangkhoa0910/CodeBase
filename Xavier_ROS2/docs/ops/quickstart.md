# Quick Start

## 1. Vào container

```bash
# SSH vào Jetson Xavier NX
ssh khoavd@<jetson-ip>

# Vào container
docker exec -it bulldog01_ros2 bash
source /bulldog01_ros2_ws/install/setup.bash
```

## 2. Kiểm tra hệ thống đang chạy

```bash
# Xem tất cả nodes đang chạy
ros2 node list

# Xem topics đang active
ros2 topic list

# Kiểm tra nhanh health
ros2 topic echo /health_status --once
ros2 topic echo /safety_status --once
```

## 3. Monitor realtime

=== "Health & Safety"
    ```bash
    ros2 topic echo /health_status
    ros2 topic echo /safety_status
    ```

=== "Navigation"
    ```bash
    ros2 topic echo /ekf/gps/filtered
    ros2 topic echo /map_status
    ros2 topic echo /lane_follow_cmd
    ```

=== "Drive Source"
    ```bash
    ros2 topic echo /drive_source_state
    ros2 topic hz /lane_follow_cmd     # AI freq
    ```

=== "Motors"
    ```bash
    ros2 topic echo /cmd_vel
    ros2 topic echo /odom
    ```

## 4. Launch manual

```bash
# Full system launch
ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py

# Chỉ safety
ros2 launch safety safety_bulldog01.launch.py

# Chỉ navigation
ros2 launch behaviour_cloning_ros2 ai_model.launch.py
```

## 5. Dừng an toàn

```bash
# Stop robot (publish zero velocity)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{}" --once

# Ctrl+C để dừng launch
# Hoặc restart container
docker restart bulldog01_ros2
```
