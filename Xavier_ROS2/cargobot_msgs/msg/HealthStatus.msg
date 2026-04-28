# HealthStatus

std_msgs/Header header

# Overall status
uint8 status
uint8 HEALTHY = 0      # All systems OK
uint8 WARNING = 1      # Some warnings detected
uint8 ERROR = 2        # Has errors or timeout

# Module counts
uint8 total_modules
uint8 healthy_count
uint8 warning_count
uint8 error_count
uint8 timeout_count    # Devices that stopped sending data

# Problem device names (to identify which device has issue)
string[] warning_devices   # List of devices with warnings (e.g., ["lidar", "imu"])
string[] error_devices     # List of devices with errors
string[] timeout_devices   # List of devices that timed out