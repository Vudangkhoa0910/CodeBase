# Sensor Fusion

EKF (Extended Kalman Filter) fuse GPS + IMU + Odometry → vị trí robot chính xác hơn.

## EKF Architecture

```mermaid
graph LR
    GPS[Ublox F9P<br/>/ublox/fix] --> EKF
    NTRIP[ntrip_client<br/>RTK correction] -->|/rtcm| GPS
    IMU[IMU TL720D<br/>/imu/data_raw] --> EKF
    ODOM[x_scout<br/>/odom] --> EKF
    
    subgraph EKF["sensor_fusion (robot_localization)"]
        direction TB
        EKF_NODE[EKF Node<br/>sensor_fusion_node.py]
    end
    
    EKF -->|/ekf/gps/filtered| RP[route_planning]
    EKF -->|/ekf/odometry/filtered| RP
    EKF -->|/ekf/imu/filtered| Other
    EKF -->|/ekf/gps/origin| Other
    EKF -->|/ekf/utm/origin| Other
```

---

## Node: `sensor_fusion_node` (Python)

**File:** `sensor_fusion/scripts/sensor_fusion_node.py`

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/ublox/fix` | NavSatFix |
| <span class="sub">SUB</span> | `/imu/data_raw` | Imu |
| <span class="sub">SUB</span> | `/odom` | Odometry |
| <span class="pub">PUB</span> | `/ekf/gps/filtered` | NavSatFix |
| <span class="pub">PUB</span> | `/ekf/odometry/filtered` | Odometry |
| <span class="pub">PUB</span> | `/ekf/imu/filtered` | Imu |
| <span class="pub">PUB</span> | `/ekf/gps/origin` | NavSatFix |
| <span class="pub">PUB</span> | `/ekf/utm/origin` | Point |

---

## GPS Accuracy Levels

| Mode | Accuracy | Cần |
|------|----------|-----|
| No fix | >10m | — |
| 3D fix | ~3-5m | Trời quang |
| SBAS fix | ~1-3m | Tín hiệu tốt |
| **RTK fix** | **~2cm** | NTRIP connection |

RTK fix: `/ublox/fix.status.status == 2` (STATUS_GBAS_FIX)

GPS threshold cho route planning: **2.0m** (`GPS_ACCEPTABLE_THRES`)

---

## RTK Setup

NTRIP client cung cấp RTCM corrections:
```
ntrip_client → /rtcm → ublox_gps driver → Ublox F9P hardware → RTK fix
```

**Config:** `ntrip_client/config/` — URL, port, mountpoint, credentials

---

## Debug
```bash
# Kiểm tra GPS fix
ros2 topic echo /ublox/fix | grep -A2 "status"

# Kiểm tra EKF GPS output
ros2 topic echo /ekf/gps/filtered

# Kiểm tra EKF odometry
ros2 topic echo /ekf/odometry/filtered

# Kiểm tra IMU
ros2 topic hz /imu/data_raw  # cần ~100Hz
```

!!! warning "EKF drift"
    Khi GPS mất fix, EKF sẽ drift theo odometry (wheel encoder).
    Scout Mini odometry: tốt cho ngắn hạn (<30s), không dùng cho navigation dài.
