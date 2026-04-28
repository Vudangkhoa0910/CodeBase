# PromptV11 — Bulldog01 ROS2 Context Index

> **Version:** 11.0 | **Date:** April 28, 2026
> **AI mới**: Đọc file này trước. Load thêm file theo task cụ thể.

## Quick Summary (30s onboard)
- **Robot**: Bulldog01 — giao hàng tự động | AgileX Scout Mini | Jetson Xavier NX
- **Container**: `bulldog01_ros2` | workspace: `/bulldog01_ros2_ws`
- **Build**: `colcon build --symlink-install && source install/setup.bash`
- **Launch**: `ros2 launch cargobot_ros2_base bulldog01_embedded_only.launch.py`
- **Active Bug**: cruise_state_manager.cpp dùng `==2` thay vì `==1` cho CRUISE → route không work

## Files trong PromptV11 — Load theo task

| File | Khi nào đọc | Tokens |
|------|-------------|--------|
| `00_INDEX.md` (file này) | Luôn đọc đầu tiên | ~50 |
| `01_SYSTEM.md` | Hardware/Docker/env details | ~200 |
| `02_TOPICS_MAP.md` | Tra cứu topic cụ thể | ~300 |
| `03_SAFETY_LAYER.md` | Làm việc với safety/health | ~250 |
| `04_AI_NAV.md` | Làm việc với AI/camera/route | ~300 |
| `05_BUGS_ACTIVE.md` | Trước khi fix bất kỳ bug nào | ~150 |

## Workspace Files Nhanh
- **Root context**: `CLAUDE.md` (overview toàn hệ thống)
- **Architecture + diagrams**: `ARCHITECTURE.md` (Mermaid diagrams)
- **Per-package**: `<package>/CLAUDE.md` (topics, params, issues)
- **Auto-gen topics**: `scripts/gen_topic_map.py` — chạy để update `02_TOPICS_MAP.md`

## Critical State tháng 4/2026
```
GPS         ✅ Working (RTK fix, /ekf/gps/filtered publishing)
IMU TL720D  ✅ Working (CAN bus, /imu/data_raw publishing)
Safety      ✅ Working (LiDAR + sonar, E_STOP logic correct)
LaneKeep    ✅ Working (camera lateral servo, lka_fusion)
AI Model    ✅ Working (ONNX TRT, behaviour_cloning_ros2)
Route Plan  ⚠️ BROKEN — cruise_state_manager bug #1 (see 05_BUGS_ACTIVE.md)
```

## MQTT
- Broker: `103.81.84.43:1883`
- s2r (server→robot): `bulldog01_5f899b_ros2/s2r/server_cmd`
- r2s (robot→server): `bulldog01_5f899b_ros2/r2s/robot_status`
