# drive_source_manager

Quản lý nguồn điều khiển robot theo độ ưu tiên: RC > Teleop > AI. Quyết định cmd_vel nào được forward xuống motion controller.

## Nodes: `drive_source_manager` | Language: Python
**Files:** `scripts/dsm_node.py` (ROS2 node) + `scripts/dsm_core.py` (logic)

## Topics
| Dir | Topic | Type | Notes |
|-----|-------|------|-------|
| SUB | `/remote_control` | RemoteControl | RC hardware input |
| SUB | `/joystick_control` | JoystickControl | Joystick/gamepad |
| SUB | `/lane_follow_cmd` | LaneFollowing | AI output (behaviour_cloning) |
| SUB | `/web_control_ready` | Bool | Web server ready signal |
| SUB | `/supervisor_command` | SupervisorCommand | Override commands |
| PUB | `/drive_source_state` | DriveSourceState | Active source + cmd |
| PUB | `/drive_state` (legacy) | DriveState | Compatibility topic |

## Priority & Timeouts
```
RC      → timeout 2.0s  (RC_TIMEOUT)
TELEOP  → timeout 1.0s  (TELE_TIMEOUT)
AI      → watchdog 0.2s (AI_WATCHDOG)  ← rất ngắn, AI phải publish liên tục
```

## Key Params (declare_parameter)
| Param | Default | Mô tả |
|-------|---------|-------|
| `RC_TIMEOUT` | 2.0s | RC mất signal → switch to HOLD |
| `TELE_TIMEOUT` | 1.0s | Teleop timeout |
| `AI_WATCHDOG` | 0.2s | AI timeout — nếu AI node lag → về HOLD |
| `MIN_AI_FREQ` | 5.0Hz | AI tần số tối thiểu |
| `HOLD_AI_GRACE` | 5.0s | Grace period khi switch to AI |
| `is_pub_legacy_topic` | True | Publish /drive_state legacy |

## Loop Rate
20Hz (0.05s timer) — giảm từ 50Hz để tối ưu CPU

## Common Issues
- AI_WATCHDOG=0.2s rất ngắn: nếu AI node bị lag GPU inference → HOLD → robot dừng
- RC_TIMEOUT=2.0s: nếu RC tắt, robot switch sang AI sau 2s (có thể surprise)
- `/drive_state` topic legacy: một số AI node cũ (ai_model_no_map.py) subscribe topic này
