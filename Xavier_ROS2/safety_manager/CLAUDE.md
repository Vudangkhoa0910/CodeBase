# safety_manager

Nhận `/health_status` từ diagnostic_aggregator, map sang `/safety_status` theo tier-based rules.

## Node: `safety_manager_node` | Language: Python
**File:** `scripts/safety_manager_node.py`

## Topics
| Dir | Topic | Type | Rate |
|-----|-------|------|------|
| SUB | `/health_status` | HealthStatus | 10Hz |
| PUB | `/safety_status` | SafetyStatus | 10Hz (watchdog 0.1s) |

## Device Tiers
| Tier | Devices | Trigger | Effect |
|------|---------|---------|--------|
| 1 — CRITICAL | LiDAR_Front_Up, LiDAR_Front_Left, Sonar_Back, Motor | ERROR | E_STOP (speed=0%) |
| 2 — IMPORTANT | Sonar_Front, Sonar_Left, Sonar_Right, Battery | WARNING | DEGRADED (speed=50%) |
| 3 — OPTIONAL | IMU, GPS | WARNING | NORMAL (speed=100%) |

## State Machine
```
HEALTHY         → NORMAL   (can_drive=True,  max_speed=1.0)
WARNING Tier3   → NORMAL   (can_drive=True,  max_speed=1.0)
WARNING Tier2   → DEGRADED (can_drive=True,  max_speed=0.5)
ERROR Tier1     → E_STOP   (can_drive=False, max_speed=0.0)
Watchdog 2s     → E_STOP   (no /health_status received)
```

## SafetyStatus Values
```python
INITIALIZING = 0
NORMAL       = 1
DEGRADED     = 2
E_STOP       = 4  # Note: not 3
```

## Params
- `watchdog_timeout`: 2.0s — trigger E_STOP nếu không nhận health_status
- `watchdog_check_rate`: 0.1s (10Hz)

## Common Issues
- Nếu diagnostic_aggregator node chết → watchdog 2s → E_STOP
- E_STOP cần `require_manual_reset=True` → phải restart node hoặc send manual reset
- Log CSV: `/docker_volume/ros2_ws/logs/health_status/DD_MM_YYYY/HH_MM_SS.csv`
