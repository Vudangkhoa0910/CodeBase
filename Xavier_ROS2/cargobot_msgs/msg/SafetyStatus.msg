# SafetyStatus

std_msgs/Header header

# Safety status (4 states)
uint8 status
uint8 INITIALIZING = 0    # System starting up
uint8 NORMAL = 1          # Normal operation
uint8 DEGRADED_SAFE = 2   # Degraded mode
uint8 E_STOP = 4          # Emergency stop

# Control flags (critical for controllers)
bool can_drive                  # Allow movement
bool can_auto                   # Allow autonomous mode
float32 max_speed_factor        # Speed limit: 0.0 - 1.0
bool require_manual_reset       # Need manual intervention

# Source health status (for logging/debug)
uint8 health_status             # Original health status (0-2)