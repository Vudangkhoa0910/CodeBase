# 02 — Topics Map

> Auto-generated on 2026-04-28 09:10 by `scripts/gen_topic_map.py`
> Re-run after adding/changing topics: `python3 scripts/gen_topic_map.py`

## All Topics

| Topic | Type | Publishers | Subscribers |
|-------|------|------------|-------------|
| `/ai/camera/front/bgr` | Image | behaviour_cloning_ros2 | — |
| `/ap_control` | ApControl | — | robot_management |
| `/battery_status` | BatteryStatus | x_scout | — |
| `/camera_front/camera/image_raw/compressed` | CompressedImage | — | behaviour_cloning_ros2 |
| `/cmd_vel` | Twist | robot_management, safety | safety, x_scout |
| `/cruise_state` | CruiseState | — | route_planning |
| `/delivery_state` | DeliveryState | — | route_planning |
| `/drive_source_state` | DriveSourceState | drive_source_manager | — |
| `/drive_state` | DriveState | drive_source_manager, safety | behaviour_cloning_ros2, safety |
| `/ekf/gps/filtered` | NavSatFix | ublox_gps | gps_diag.py, route_planning, sensor_fusion, ublox_gps |
| `/ekf/imu/filtered` | Imu | — | route_planning |
| `/ekf/odometry/filtered` | Odometry | — | gps_diag.py |
| `/filtered/laser_scan/topic` | LaserScan | — | safety |
| `/global_path_gps` | GlobalPath | — | route_planning |
| `/health_status` | HealthStatus | — | safety_manager |
| `/high_cmd_tele` | Int32 | — | behaviour_cloning_ros2 |
| `/imu/data` | Imu | imu_tl720d | route_planning, sensor_fusion |
| `/joystick_control` | JoystickControl | safety | drive_source_manager, robot_management, safety |
| `/keyboard_input` | String | — | collect_map_gps |
| `/lane_follow_cmd` | LaneFollowing | behaviour_cloning_ros2, lane_keep_assist | drive_source_manager, lane_keep_assist_sim, robot_management, safety |
| `/lane_follow_cmd_raw` | LaneFollowing | lane_keep_assist_sim | lane_keep_assist |
| `/laser_scan/back` | LaserScan | safety | — |
| `/laser_scan/front_sonar_down` | LaserScan | safety | — |
| `/laser_scan/front_sonar_downL` | LaserScan | safety | — |
| `/laser_scan/front_sonar_downR` | LaserScan | safety | — |
| `/laser_scan/front_sonar_upL` | LaserScan | safety | — |
| `/laser_scan/front_sonar_upR` | LaserScan | safety | — |
| `/laser_scan/sonar_left` | LaserScan | safety | — |
| `/laser_scan/sonar_right` | LaserScan | safety | — |
| `/lateral_servo_cmd` | Twist | lane_keep_assist | — |
| `/lateral_servo_correction` | Twist | lane_keep_assist, lane_keep_assist_sim | lane_keep_assist |
| `/lateral_servo_debug_image/compressed` | CompressedImage | lane_keep_assist | — |
| `/lateral_servo_status` | String | lane_keep_assist, lane_keep_assist_sim | lane_keep_assist |
| `/led_mode` | Int16 | — | pi_bridge |
| `/lid/cmd` | LidCmd | — | pi_bridge |
| `/lid/status` | LidStatus | pi_bridge | — |
| `/lidar2D_front_down` | LaserScan | — | safety |
| `/lidar2D_front_left` | LaserScan | — | safety |
| `/lka_enable` | Bool | lane_keep_assist_sim | lane_keep_assist |
| `/lka_fusion_debug` | String | lane_keep_assist | lane_keep_assist_sim |
| `/lka_fusion_state` | Float32MultiArray | lane_keep_assist | lane_keep_assist |
| `/map_status` | MapStatus | lane_keep_assist_sim | behaviour_cloning_ros2, lane_keep_assist |
| `/motion_control` | MotionControl | safety | robot_management, safety |
| `/motion_stt` | MotionStatus | robot_management | behaviour_cloning_ros2 |
| `/odom` | Odometry | x_scout | behaviour_cloning_ros2, robot_management, route_planning, safety, sensor_fusion |
| `/operation_state` | OperationState | — | route_planning |
| `/ping` | Float32 | pi_bridge | — |
| `/rc/in` | RCIn | x_scout | remote_control |
| `/remote_control` | RemoteControl | — | drive_source_manager, robot_management, safety |
| `/robot_offset` | Float32 | tune_offset.py | behaviour_cloning_ros2 |
| `/robot_status` | RobotStatus | — | behaviour_cloning_ros2, mqtt_bridge, route_planning |
| `/routed_map` | Image | route_planning | behaviour_cloning_ros2, diagnose_ai.py |
| `/safety_limit_speed` | Safety | safety | robot_management |
| `/safety_status` | SafetyStatus | safety_manager | — |
| `/semantic_safety_status` | String | safety | safety |
| `/semantic_speed_limit` | Float32 | safety | safety |
| `/server_cmd` | ServerCommand | — | route_planning |
| `/sonar/back` | Range | — | safety |
| `/sonar/front_down` | Range | — | safety |
| `/sonar/front_downL` | Range | — | safety |
| `/sonar/front_downR` | Range | — | safety |
| `/sonar/front_upL` | Range | — | safety |
| `/sonar/front_upR` | Range | — | safety |
| `/sonar/left` | Range | — | safety |
| `/sonar/right` | Range | — | safety |
| `/speaker_mode` | Int8 | — | pi_bridge |
| `/supervisor_command` | SupervisorCommand | — | drive_source_manager |
| `/temperature/pi` | Int16 | pi_bridge | — |
| `/ublox/fix` | NavSatFix | ublox_gps | collect_map_gps, gps_diag.py, route_planning, sensor_fusion, ublox_gps |
| `/web_control_ready` | Bool | — | drive_source_manager |
| `/wheel_drive_mode` | UInt8 | — | x_scout |
| `ekf/gps/filtered` | NavSatFix | sensor_fusion | — |
| `ekf/gps/origin` | NavSatFix | sensor_fusion | — |
| `ekf/imu/filtered` | Imu | sensor_fusion | — |
| `ekf/odometry/filtered` | Odometry | sensor_fusion | — |
| `ekf/utm/origin` | Point | sensor_fusion | — |
| `fix` | NavSatFix | — | ntrip_client |
| `global_path_gps` | GlobalPath | route_planning | — |
| `keyboard_input` | String | collect_map_gps | — |
| `map_status` | MapStatus | route_planning | — |
| `mavros/rc/in` | RCIn | — | remote_control |
| `nmea` | Sentence | — | ntrip_client |
| `remote_control` | RemoteControl | remote_control | — |
| `robot_offset` | Float32 | behaviour_cloning_ros2 | — |
| `route_planner` | RoutePlanningNew | route_planning | — |
| `rtcm` | self._rtcm_message_type | ntrip_client | — |

## Topics by Package

### `behaviour_cloning_ros2`
**Publishes:** `/ai/camera/front/bgr`, `/lane_follow_cmd`, `robot_offset`
**Subscribes:** `/camera_front/camera/image_raw/compressed`, `/drive_state`, `/high_cmd_tele`, `/map_status`, `/motion_stt`, `/odom`, `/robot_offset`, `/robot_status`, `/routed_map`

### `collect_map_gps`
**Publishes:** `keyboard_input`
**Subscribes:** `/keyboard_input`, `/ublox/fix`

### `diagnose_ai.py`
**Subscribes:** `/routed_map`

### `drive_source_manager`
**Publishes:** `/drive_source_state`, `/drive_state`
**Subscribes:** `/joystick_control`, `/lane_follow_cmd`, `/remote_control`, `/supervisor_command`, `/web_control_ready`

### `gps_diag.py`
**Subscribes:** `/ekf/gps/filtered`, `/ekf/odometry/filtered`, `/ublox/fix`

### `imu_tl720d`
**Publishes:** `/imu/data`

### `lane_keep_assist`
**Publishes:** `/lane_follow_cmd`, `/lateral_servo_cmd`, `/lateral_servo_correction`, `/lateral_servo_debug_image/compressed`, `/lateral_servo_status`, `/lka_fusion_debug`, `/lka_fusion_state`
**Subscribes:** `/lane_follow_cmd_raw`, `/lateral_servo_correction`, `/lateral_servo_status`, `/lka_enable`, `/lka_fusion_state`, `/map_status`

### `lane_keep_assist_sim`
**Publishes:** `/lane_follow_cmd_raw`, `/lateral_servo_correction`, `/lateral_servo_status`, `/lka_enable`, `/map_status`
**Subscribes:** `/lane_follow_cmd`, `/lka_fusion_debug`

### `mqtt_bridge`
**Subscribes:** `/robot_status`

### `ntrip_client`
**Publishes:** `rtcm`
**Subscribes:** `fix`, `nmea`

### `pi_bridge`
**Publishes:** `/lid/status`, `/ping`, `/temperature/pi`
**Subscribes:** `/led_mode`, `/lid/cmd`, `/speaker_mode`

### `remote_control`
**Publishes:** `remote_control`
**Subscribes:** `/rc/in`, `mavros/rc/in`

### `robot_management`
**Publishes:** `/cmd_vel`, `/motion_stt`
**Subscribes:** `/ap_control`, `/joystick_control`, `/lane_follow_cmd`, `/motion_control`, `/odom`, `/remote_control`, `/safety_limit_speed`

### `route_planning`
**Publishes:** `/routed_map`, `global_path_gps`, `map_status`, `route_planner`
**Subscribes:** `/cruise_state`, `/delivery_state`, `/ekf/gps/filtered`, `/ekf/imu/filtered`, `/global_path_gps`, `/imu/data`, `/odom`, `/operation_state`, `/robot_status`, `/server_cmd`, `/ublox/fix`

### `safety`
**Publishes:** `/cmd_vel`, `/drive_state`, `/joystick_control`, `/laser_scan/back`, `/laser_scan/front_sonar_down`, `/laser_scan/front_sonar_downL`, `/laser_scan/front_sonar_downR`, `/laser_scan/front_sonar_upL`, `/laser_scan/front_sonar_upR`, `/laser_scan/sonar_left`, `/laser_scan/sonar_right`, `/motion_control`, `/safety_limit_speed`, `/semantic_safety_status`, `/semantic_speed_limit`
**Subscribes:** `/cmd_vel`, `/drive_state`, `/filtered/laser_scan/topic`, `/joystick_control`, `/lane_follow_cmd`, `/lidar2D_front_down`, `/lidar2D_front_left`, `/motion_control`, `/odom`, `/remote_control`, `/semantic_safety_status`, `/semantic_speed_limit`, `/sonar/back`, `/sonar/front_down`, `/sonar/front_downL`, `/sonar/front_downR`, `/sonar/front_upL`, `/sonar/front_upR`, `/sonar/left`, `/sonar/right`

### `safety_manager`
**Publishes:** `/safety_status`
**Subscribes:** `/health_status`

### `sensor_fusion`
**Publishes:** `ekf/gps/filtered`, `ekf/gps/origin`, `ekf/imu/filtered`, `ekf/odometry/filtered`, `ekf/utm/origin`
**Subscribes:** `/ekf/gps/filtered`, `/imu/data`, `/odom`, `/ublox/fix`

### `tune_offset.py`
**Publishes:** `/robot_offset`

### `ublox_gps`
**Publishes:** `/ekf/gps/filtered`, `/ublox/fix`
**Subscribes:** `/ekf/gps/filtered`, `/ublox/fix`

### `x_scout`
**Publishes:** `/battery_status`, `/odom`, `/rc/in`
**Subscribes:** `/cmd_vel`, `/wheel_drive_mode`
