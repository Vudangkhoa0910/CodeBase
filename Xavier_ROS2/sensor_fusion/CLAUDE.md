# sensor_fusion

EKF (Extended Kalman Filter) fuse GPS + IMU + Odometry → vị trí robot chính xác hơn.

## Node: `sensor_fusion_node` | Language: Python
**File:** `scripts/sensor_fusion_node.py`

## Topics
| Dir | Topic | Type | Notes |
|-----|-------|------|-------|
| SUB | `/ublox/fix` | NavSatFix | Raw GPS từ Ublox F9P |
| SUB | `/imu/data_raw` | Imu | IMU TL720D |
| SUB | `/odom` | Odometry | Wheel odometry từ x_scout |
| PUB | `/ekf/gps/filtered` | NavSatFix | **GPS sau EKF** → route_planning |
| PUB | `/ekf/odometry/filtered` | Odometry | Odometry sau EKF |
| PUB | `/ekf/gps/origin` | NavSatFix | GPS origin reference |
| PUB | `/ekf/utm/origin` | Point | UTM origin reference |
| PUB | `/ekf/imu/filtered` | Imu | IMU sau EKF |

## EKF Config
- Framework: `robot_localization` (ROS2 Humble)
- Config file: `config/` — chứa EKF parameters
- UTM zone: 49Q (Việt Nam)

## GPS Accuracy
- Ublox F9P RTK mode: ~2cm accuracy (cần NTRIP RTK correction)
- RTK fix: `/ublox/fix.status.status == 2` (STATUS_GBAS_FIX)
- GPS threshold cho route planning: 2.0m (GPS_ACCEPTABLE_THRES)

## NTRIP RTK
Package `ntrip_client` cung cấp RTCM corrections → `/rtcm` → Ublox F9P → RTK fix

## Common Issues
- Nếu `/ekf/gps/filtered` không publish → check `/ublox/fix` và `/imu/data_raw` đang publish
- EKF drift khi GPS mất fix → robot localization sẽ drift theo odometry
- IMU TL720D: dùng CAN bus (không phải I2C/SPI) — cần `/dev/can0` up trước khi start
