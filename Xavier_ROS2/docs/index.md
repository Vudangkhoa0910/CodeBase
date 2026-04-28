<div class="hero-banner">
<h1>Bulldog01 ROS2</h1>
<p>Autonomous Delivery Robot · Jetson Xavier NX · ROS2 Humble</p>
</div>

## Trạng thái hệ thống (28/04/2026)

| Module | Status | Notes |
|--------|--------|-------|
| GPS (RTK) | <span class="status-ok">OK</span> | `/ekf/gps/filtered` publishing |
| IMU TL720D | <span class="status-ok">OK</span> | CAN bus, `/imu/data_raw` |
| Safety Layer | <span class="status-ok">OK</span> | LiDAR + sonar, E_STOP logic |
| AI Model | <span class="status-ok">OK</span> | ONNX TRT, behaviour_cloning_ros2 |
| Lane Keep Assist | <span class="status-ok">OK</span> | Camera lateral servo |
| Route Planning | <span class="status-error">BROKEN</span> | Bug #1: cruise_state_manager.cpp |

!!! danger "Active Bug — Route Planning"
    `cruise_state_manager.cpp` dùng `operation_mode_cmd == 2` thay vì `== 1` cho CRUISE.
    Robot không thể thực hiện mission từ web server.
    Chi tiết: [Active Bugs](bugs.md)

---

## Quick Start

=== "Vào container"
    ```bash
    docker exec -it bulldog01_ros2 bash
    source /bulldog01_ros2_ws/install/setup.bash
    ```

=== "Build"
    ```bash
    cd /bulldog01_ros2_ws
    colcon build --symlink-install
    source install/setup.bash
    ```

=== "Launch"
    ```bash
    ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py
    ```

=== "Debug"
    ```bash
    ros2 topic list
    ros2 topic echo /health_status
    ros2 topic echo /safety_status
    ```

---

## Data Flow Tổng Quan

```mermaid
graph LR
    S[Sensors<br/>LiDAR/IMU/GPS/Camera] --> D[diagnostic_aggregator]
    D -->|/health_status| SM[safety_manager]
    SM -->|/safety_status| OP[OperationMode]
    OP -->|/operation_state| DSM[drive_source_manager]
    DSM -->|/drive_source_state| MC[motion_control]
    MC -->|/cmd_vel| HW[x_scout Motors]
    AI[behaviour_cloning<br/>ONNX Model] -->|/lane_follow_cmd| DSM
    ROUTE[route_planning<br/>OSM GPS] -->|/routed_map| AI
    MQTT[mqtt_bridge] -->|/server_cmd| OP
    MQTT -->|/server_cmd| ROUTE
```

---

## Packages Chính

<div class="package-grid">
<div class="package-card">
<h3>safety_manager</h3>
<p>Health → Safety state machine. Tier-based E_STOP logic.</p>
<a href="packages/safety_manager/">Chi tiết →</a>
</div>
<div class="package-card">
<h3>drive_source_manager</h3>
<p>Quản lý nguồn điều khiển: RC > Teleop > AI priority.</p>
<a href="packages/drive_source_manager/">Chi tiết →</a>
</div>
<div class="package-card">
<h3>behaviour_cloning_ros2</h3>
<p>ONNX AI model inference. Camera + map → steering command.</p>
<a href="packages/behaviour_cloning/">Chi tiết →</a>
</div>
<div class="package-card">
<h3>route_planning</h3>
<p>GPS route planning trên OSM map. scipy KDTree.</p>
<a href="packages/route_planning/">Chi tiết →</a>
</div>
<div class="package-card">
<h3>sensor_fusion</h3>
<p>EKF fuse GPS + IMU + Odometry. robot_localization.</p>
<a href="packages/sensor_fusion/">Chi tiết →</a>
</div>
<div class="package-card">
<h3>mqtt_bridge</h3>
<p>Web server ↔ ROS2 bridge qua MQTT 4G/WiFi.</p>
<a href="packages/mqtt_bridge/">Chi tiết →</a>
</div>
</div>

---

## Robot Identity

```yaml
Platform:   AgileX Scout Mini (4-wheel differential drive)
Compute:    NVIDIA Jetson Xavier NX (Ubuntu 20.04)
Container:  bulldog01_ros2
Robot ID:   bulldog01_5f899b_ros2
MQTT:       103.81.84.43:1883
```
