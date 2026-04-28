# Drive Source Manager

Quản lý nguồn điều khiển robot theo độ ưu tiên. Quyết định cmd_vel nào được forward xuống motion controller.

## Priority Architecture

```mermaid
graph TD
    RC[RC Hardware<br/>/remote_control] -->|priority 1| DSM
    JOY[Joystick<br/>/joystick_control] -->|priority 2| DSM
    AI[AI Model<br/>/lane_follow_cmd] -->|priority 3| DSM
    WEB[Web Control<br/>/web_control_ready] --> DSM
    SUP[Supervisor<br/>/supervisor_command] --> DSM

    DSM[drive_source_manager<br/>dsm_node.py] -->|/drive_source_state| MC[robot_management<br/>motion_control]
    DSM -->|/drive_state legacy| AI2[behaviour_cloning]
```

---

## Node: `drive_source_manager` (Python)

**Files:**
- `drive_source_manager/scripts/dsm_node.py` — ROS2 node wrapper
- `drive_source_manager/scripts/dsm_core.py` — Business logic

### Topics
| Direction | Topic | Type |
|-----------|-------|------|
| <span class="sub">SUB</span> | `/remote_control` | RemoteControl |
| <span class="sub">SUB</span> | `/joystick_control` | JoystickControl |
| <span class="sub">SUB</span> | `/lane_follow_cmd` | LaneFollowing |
| <span class="sub">SUB</span> | `/web_control_ready` | Bool |
| <span class="sub">SUB</span> | `/supervisor_command` | SupervisorCommand |
| <span class="pub">PUB</span> | `/drive_source_state` | DriveSourceState |
| <span class="pub">PUB</span> | `/drive_state` (legacy) | DriveState |

### FSM Timeout Rules

```mermaid
stateDiagram-v2
    [*] --> HOLD
    HOLD --> RC : /remote_control + switch ON
    HOLD --> TELEOP : /joystick_control
    HOLD --> AI : /lane_follow_cmd + AI active

    RC --> HOLD : timeout 2.0s
    TELEOP --> HOLD : timeout 1.0s
    AI --> HOLD : watchdog 0.2s

    RC --> TELEOP : joystick override
    TELEOP --> RC : RC switch ON
```

### Parameters
| Param | Default | Mô tả |
|-------|---------|-------|
| `RC_TIMEOUT` | 2.0s | RC mất signal → HOLD |
| `TELE_TIMEOUT` | 1.0s | Teleop timeout |
| `AI_WATCHDOG` | **0.2s** | AI timeout — rất ngắn! |
| `MIN_AI_FREQ` | 5.0Hz | Tần số tối thiểu của AI |
| `HOLD_AI_GRACE` | 5.0s | Grace khi switch sang AI mode |
| `is_pub_legacy_topic` | True | Publish /drive_state |

**Loop rate:** 20Hz (0.05s timer) — giảm từ 50Hz để tiết kiệm CPU

!!! danger "AI Watchdog 0.2s"
    Nếu AI inference bị lag (GPU overload, model load chậm) → DSM switch về HOLD → robot dừng đột ngột.
    Theo dõi AI publish rate: `ros2 topic hz /lane_follow_cmd`

---

## Debug
```bash
# Xem drive source hiện tại
ros2 topic echo /drive_source_state

# Kiểm tra AI đang publish đủ freq
ros2 topic hz /lane_follow_cmd  # cần > 5Hz

# Kiểm tra RC signal
ros2 topic echo /remote_control
```
