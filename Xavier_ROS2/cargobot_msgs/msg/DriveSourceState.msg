
# ===== Fields =====
std_msgs/Header header
string current_mode           # Current active mode name (e.g., "RC_DIRECT", "SERIAL_HOLD")
string previous_mode          # Previous mode name
string[] ready_sources        # Ready source names (e.g., ["RC_DIRECT", "SERIAL_TELE"])
string[] flags               # Active flags and settings as strings
string reason               # Reason for transition to debug/audit