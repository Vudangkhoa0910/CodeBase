# Bulldog01 — System Architecture

> File này dành cho AI/Dev cần hiểu sâu hơn. Xem `CLAUDE.md` trước để có overview.

## 1. Full System Data Flow

```mermaid
graph TD
    subgraph Sensors["🔌 Sensors & Drivers"]
        LIDAR[ldlidar_stl_ros2\n/scan/lidar2d/up]
        SONAR[sensor_hub\n/sonar/*]
        IMU[imu_tl720d\n/imu/data_raw]
        GPS_RAW[ublox_gps\n/ublox/fix]
        CAM[gscam container\n/camera_front/.../compressed]
        ODOM[x_scout\n/odom]
        RC[remote_control\n/remote_control]
    end

    subgraph Fusion["🧮 Sensor Fusion"]
        EKF[sensor_fusion\nrobot_localization EKF]
        GPS_RAW --> EKF
        IMU --> EKF
        ODOM --> EKF
        EKF -->|/ekf/gps/filtered| ROUTE
        EKF -->|/ekf/odometry/filtered| ROUTE
    end

    subgraph Safety["🛡️ Safety Pipeline"]
        MERGE[laserscan_multi_merger\n/scan_multi]
        FILT[laser_filtered_medfilt\n/filtered/laser_scan/topic]
        OBS[safety_bulldog01_ros2\nobstacle detection]
        LIDAR --> MERGE
        SONAR --> MERGE
        MERGE --> FILT
        FILT --> OBS
        SONAR --> OBS
        OBS -->|/safety_limit_speed| MOTION
    end

    subgraph Health["💊 Health Monitoring"]
        DIAG[diagnostic_aggregator C++\n10Hz polling all checkers]
        LIDAR -.->|status| DIAG
        SONAR -.->|status| DIAG
        IMU -.->|status| DIAG
        GPS_RAW -.->|status| DIAG
        DIAG -->|/health_status| SM[safety_manager\nHealth→Safety FSM]
        SM -->|/safety_status| OM
    end

    subgraph Control["🎮 Control Layer"]
        MQTT[mqtt_bridge\nMQTT↔ROS2]
        ROUTE[route_planning\nroute_planner_v2.py]
        LKA[lane_keep_assist\nlateral_servo]
        AI[behaviour_cloning_ros2\nONNX model]
        DSM[drive_source_manager\nPriority: RC>Tele>AI]
        OM[OperationModeManager]

        MQTT -->|/server_cmd| ROUTE
        MQTT -->|/server_cmd| OM
        ROUTE -->|/map_status| AI
        ROUTE -->|/routed_map| AI
        CAM --> AI
        CAM --> LKA
        AI -->|/lane_follow_cmd| DSM
        LKA -->|/lane_follow_cmd_raw| AI
        RC -->|/remote_control| DSM
        OM -->|/operation_state| ROUTE
    end

    subgraph Motion["🚗 Motion"]
        MOTION[robot_management\nmotion_control_no_map.py]
        SCOUT[x_scout\nCAN driver]
        DSM -->|/drive_source_state| MOTION
        MOTION -->|/cmd_vel| SCOUT
        MOTION -->|/motion_stt| AI
        SCOUT -->|/odom| ODOM
    end
```

---

## 2. Safety State Machine

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> NORMAL: health received

    NORMAL --> DEGRADED_SAFE: WARNING on Tier2 device\n(Sonar_F/L/R, Battery)
    NORMAL --> E_STOP: ERROR on Tier1 device\n(LiDAR_Front, Sonar_Back, Motor)

    DEGRADED_SAFE --> NORMAL: all devices healthy
    DEGRADED_SAFE --> E_STOP: Tier1 ERROR

    E_STOP --> NORMAL: manual reset\n(require_manual_reset=True)

    NORMAL --> E_STOP: watchdog timeout 2s\n(no /health_status)
```

**Tier mapping:**
| Tier | Devices | Effect |
|------|---------|--------|
| 1 — CRITICAL | LiDAR_Front_Up, LiDAR_Front_Left, Sonar_Back, Motor | ERROR → E_STOP (0% speed) |
| 2 — IMPORTANT | Sonar_Front, Sonar_Left, Sonar_Right, Battery | WARNING → DEGRADED (50% speed) |
| 3 — OPTIONAL | IMU, GPS | WARNING → no speed change |

---

## 3. Drive Source Manager — Priority FSM

```mermaid
stateDiagram-v2
    [*] --> HOLD
    HOLD --> RC: /remote_control received\n& RC switch ON
    HOLD --> TELEOP: /joystick_control received
    HOLD --> AI: /lane_follow_cmd received\n& drive_source_state = AI

    RC --> HOLD: RC timeout (2s) or switch OFF
    TELEOP --> HOLD: TELE timeout (1s)
    AI --> HOLD: AI watchdog (0.2s)

    RC --> TELEOP: joystick override
    TELEOP --> RC: RC switch ON
```

**Topics:**
| Sub | Topic | Loại |
|-----|-------|------|
| SUB | `/remote_control` | RemoteControl |
| SUB | `/joystick_control` | JoystickControl |
| SUB | `/lane_follow_cmd` | LaneFollowing |
| SUB | `/web_control_ready` | Bool |
| SUB | `/supervisor_command` | SupervisorCommand |
| PUB | `/drive_source_state` | DriveSourceState |
| PUB | `/drive_state` (legacy) | DriveState |

---

## 4. AI Navigation Pipeline

```mermaid
graph LR
    CAM[Camera RTSP\n640×480 BGR] -->|CompressedImage| PREPROC
    ROUTE_MAP[routed_map\n160×160 BGR] -->|Image| PREPROC
    subgraph AI["behaviour_cloning_ros2 (ONNX)"]
        PREPROC[preprocess\nresize 256×256\nnormalize ImageNet]
        MODEL[ONNX Model\nbulldog_sumtn_adaptive_full\n_ocp_pnk_v4_v8_256_e77]
        POSTPROC[postprocess\nadjust_steering]
        PREPROC --> MODEL
        MODEL --> POSTPROC
    end
    POSTPROC -->|/lane_follow_cmd\nangular_vel, linear_vel| DSM[drive_source_manager]
    ODOM[/odom] --> AI
    MOTION_STT[/motion_stt] --> AI
    OFFSET[/robot_offset] --> AI
```

**Model info:**
- Input 1: Camera image `[1, 3, 256, 256]` float32, BGR → normalize ImageNet
- Input 2: Routed map `[1, 3, 128, 128]` float32, crop center 128×128
- Output: `[AV, LV]` — angular velocity, linear velocity
- TRT cache: `trt_cache/` (Jetson TensorRT optimization)

---

## 5. GPS Navigation Pipeline

```mermaid
graph TD
    GPS[Ublox F9P\n/ublox/fix NavSatFix]
    NTRIP[ntrip_client\nRTK correction]
    IMU2[/imu/data_raw]
    ODOM2[/odom]
    EKF2[sensor_fusion\nrobot_localization EKF]
    ROUTE2[route_planner_v2.py\nOSM + scipy KDTree]
    MAP_PUB[routed_map_publisher\n160×160 colored map]

    NTRIP -->|/rtcm| GPS
    GPS --> EKF2
    IMU2 --> EKF2
    ODOM2 --> EKF2
    EKF2 -->|/ekf/gps/filtered| ROUTE2
    ROUTE2 -->|/map_status| MAP_PUB
    ROUTE2 -->|/global_path_gps| MAP_PUB
    MAP_PUB -->|/routed_map Image| AI2[behaviour_cloning_ros2]
    MAP_PUB -->|/map_status MapStatus| AI2
```

**OSM Map:** UTM zone 49Q | Stored in `route_planning/map/` | Loaded via OSMnx + scipy KDTree

---

## 6. Complete Topic Reference

| Topic | Type | Publisher | Subscribers |
|-------|------|-----------|-------------|
| `/scan/lidar2d/up` | LaserScan | ldlidar_stl_ros2 | laserscan_multi_merger, diag_aggregator |
| `/sonar/back` | LaserScan | sensor_hub | laserscan_multi_merger, safety, diag_aggregator |
| `/scan_multi` | LaserScan | laserscan_multi_merger | laser_filtered_medfilt |
| `/filtered/laser_scan/topic` | LaserScan | laser_filtered_medfilt | safety_bulldog01_ros2 |
| `/safety_limit_speed` | Safety | safety_bulldog01_ros2 | robot_management |
| `/imu/data_raw` | Imu | imu_tl720d | sensor_fusion, diag_aggregator |
| `/ublox/fix` | NavSatFix | ublox_gps | sensor_fusion, diag_aggregator |
| `/odom` | Odometry | x_scout | sensor_fusion, route_planning, robot_management, AI |
| `/ekf/gps/filtered` | NavSatFix | sensor_fusion | route_planning |
| `/ekf/odometry/filtered` | Odometry | sensor_fusion | route_planning |
| `/health_status` | HealthStatus | diagnostic_aggregator | safety_manager |
| `/safety_status` | SafetyStatus | safety_manager | operation_mode_manager |
| `/remote_control` | RemoteControl | remote_control | drive_source_manager, robot_management |
| `/joystick_control` | JoystickControl | remote_control | drive_source_manager |
| `/server_cmd` | ServerCommand | mqtt_bridge | route_planning, operation_mode |
| `/operation_state` | OperationState | operation_mode_manager | route_planning, drive_source |
| `/map_status` | MapStatus | route_planning | behaviour_cloning, lane_keep_assist |
| `/routed_map` | Image | routed_map_publisher | behaviour_cloning |
| `/global_path_gps` | GlobalPath | route_planning | routed_map_publisher |
| `/camera_front/camera/image_raw/compressed` | CompressedImage | gscam | behaviour_cloning, lane_keep_assist |
| `/lane_follow_cmd_raw` | LaneFollowing | lane_keep_assist | lka_fusion_node |
| `/lane_follow_cmd` | LaneFollowing | behaviour_cloning / lka_fusion | drive_source_manager, robot_management |
| `/drive_source_state` | DriveSourceState | drive_source_manager | robot_management |
| `/drive_state` | DriveState (legacy) | drive_source_manager | behaviour_cloning |
| `/motion_stt` | MotionStatus | robot_management | behaviour_cloning |
| `/cmd_vel` | Twist | robot_management | x_scout |
| `/robot_status` | RobotStatus | robot_management | mqtt_bridge |
| `/robot_offset` | Float32 | tune_offset.py (manual) | behaviour_cloning |

---

## 7. File Paths Quan Trọng

```
# Container paths
/bulldog01_ros2_ws/
├── src/                          # Source packages (= host volume)
├── install/                      # Built artifacts
└── logs/                         # Runtime logs

/docker_volume/ros2_ws/logs/health_status/DD_MM_YYYY/HH_MM_SS.csv

# Model
install/behaviour_cloning_ros2/share/behaviour_cloning_ros2/models/
  bulldog_sumtn_adaptive_full_ocp_pnk_v4_v8_256_e77_a100_bgr.onnx

# Map (OSM)
install/route_planning/share/route_planning/map/

# LiDAR config
ldlidar_stl_ros2/config/ld19.yaml
```

---

## 8. Docker Network Architecture

```
Jetson Xavier NX (host)
├── Container: bulldog01_ros2  (--network=host)
│     ROS2 DDS: tất cả topics
├── Container: gscam_front     (--network=host)
│     Pub: /camera_front/camera/image_raw/compressed
└── Hardware: /dev/can0, /dev/ttySENSOR_HUB, USB GPS
```

Cả 2 containers dùng `--network=host` → DDS tự discover topics.
