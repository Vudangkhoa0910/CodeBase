# SupervisorCommand.msg
# Combined supervisor override and desired mode command

std_msgs/Header header

# Override control
bool override_active          # Enable/disable supervisor override
string desired_mode          # Desired mode when override is active
                            # Valid values: "RC_DIRECT", "SERIAL_TELE", "SERIAL_AI", "SUP_WEB"
                            # Empty string when override_active=false

# Reason for override
string reason               # Human-readable reason for debugging/audit
