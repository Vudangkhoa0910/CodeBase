# GPS & NTRIP

Ublox F9P GPS với RTK correction qua NTRIP client.

## GPS Architecture

```mermaid
graph LR
    F9P[Ublox F9P Hardware<br/>USB/Serial] --> UBX[ublox_gps driver<br/>C++ node]
    NTRIP_SRV[NTRIP Server<br/>Internet RTK] --> NC[ntrip_client<br/>/rtcm]
    NC -->|RTCM corrections| F9P
    UBX -->|/ublox/fix NavSatFix| EKF[sensor_fusion EKF]
    EKF -->|/ekf/gps/filtered| RP[route_planning]
```

---

## Packages

### ublox_gps
- **Driver:** `ublox/ublox_gps` (C++)
- **Output:** `/ublox/fix` (NavSatFix), `/ublox/navpvt`, etc.
- **Config:** `ublox_gps/config/`

### ntrip_client
- **Purpose:** Kết nối NTRIP caster, nhận RTCM corrections, gửi về GPS hardware
- **Output:** `/rtcm` (rtcm_msgs/Message)
- **Config:** `ntrip_client/config/` — URL, port, mountpoint, credentials

---

## GPS Fix Levels
| Status | Code | Accuracy |
|--------|------|----------|
| No fix | -1 | — |
| 2D fix | 0 | >10m |
| 3D fix | 1 | ~3-5m |
| **RTK fix** | **2** | **~2cm** |

```bash
# Kiểm tra fix status
ros2 topic echo /ublox/fix | grep "status"
# status.status: 2 = RTK fix
```

---

## Debug
```bash
ros2 topic echo /ublox/fix
ros2 topic hz /ublox/fix        # cần ~10Hz
ros2 topic echo /ekf/gps/filtered
ros2 topic hz /rtcm              # NTRIP corrections đang đến
```
