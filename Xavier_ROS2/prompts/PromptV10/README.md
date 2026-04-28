# PromptV10 — Bulldog01 ROS2 Project Context

> **Version:** 10.0 | **Date:** March 4, 2026  
> **Dành cho:** AI assistant mới bắt đầu làm việc với dự án Bulldog01

## Đọc theo thứ tự sau:

| File | Nội dung |
|------|----------|
| [`01_MASTER_PROMPT.md`](01_MASTER_PROMPT.md) | Tổng quan dự án, hardware, môi trường, nguyên tắc làm việc |
| [`02_ARCHITECTURE.md`](02_ARCHITECTURE.md) | Pipeline, topics, packages, file paths quan trọng |
| [`03_STATE_MACHINES.md`](03_STATE_MACHINES.md) | Tất cả state machines và message types |
| [`04_ROUTE_PLANNING.md`](04_ROUTE_PLANNING.md) | Route planning chi tiết + toàn bộ bugs đã fix |
| [`05_PENDING_FIXES.md`](05_PENDING_FIXES.md) | **CÁC BUG CHƯA FIX — ĐỌC KỸ TRƯỚC KHI LÀM VIỆC** |
| [`06_TROUBLESHOOTING.md`](06_TROUBLESHOOTING.md) | Debug commands, known issues, checklist |

## TL;DR — Trạng thái hiện tại

- **Mục tiêu chính**: Fix lỗi "Route Unavailable" khi đặt waypoints từ web server
- **Bug quan trọng nhất**: `cruise_state_manager.cpp` dùng `operation_mode_cmd == 2` cho CRUISE nhưng CRUISE=1, DEVELOPER=2 → state machine không bao giờ xử lý CRUISE command
- **Trạng thái**: GPS ✅ | IMU ✅ | Safety ✅ | Route Planning ⚠️ (route_check luôn=1)
- **Container**: `bulldog01_ros2` trên Jetson Xavier NX
- **Workspace host**: `/home/khoavd/docker_volume/bulldog01_ros2_ws/`
- **Workspace container**: `/bulldog01_ros2_ws/`
