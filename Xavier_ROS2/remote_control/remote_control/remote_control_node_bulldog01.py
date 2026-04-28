import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
remote_control_node_bulldog01.py – ROS 2 Humble port
Exact port from ROS1 bulldog01 remote_control_node_scout.py
Channel mappings for Bulldog01 hardware (Futaba RC)

ROS1 Original: bulldog01/catkin_ws/src/dev/remote_control/scripts/remote_control_node_scout.py
"""
import rclpy
from rclpy.node import Node

from cargobot_msgs.msg import RCIn
from cargobot_msgs.msg import RemoteControl


# ============================================================================
# BULLDOG01 Channel Mappings - EXACT FROM ROS1 remote_control_node_bulldog.py
# ============================================================================
AS_EQUAL = 20         # The values oscillate in range +/- 20 are considered as equal (FROM ROS1)

# Channel assignments - EXACT FROM ROS1 remote_control_node_bulldog.py
# NOTE: These are ARRAY INDICES (0-based)
E_STP_CH = 11               # Emergency Stop (disabled in ROS1, using e_stop_1 only)
EN_RC_CH = 4                # ENABLE_RC / Drive Mode switch (SWB) - FROM ROS1
OP_MOD_CH = 5               # OPERATION_MODE selection (SWC) - FROM ROS1
OPEN_LID_CH = 7             # Control open lid - FROM ROS1
LIN_VEL_CH = 3              # Linear velocity (left joystick forward/reverse) - FROM ROS1
ANG_VEL_CH = 0              # Angular velocity (right joystick left/right) - FROM ROS1
EN_CD_CH = 6                # Enable Collect data - FROM ROS1

# Threshold values - EXACT FROM ROS1
E_STP_TH_1 = 2011           # E-stop threshold 1 (FROM ROS1)
E_STP_TH_2 = 988            # E-stop threshold 2 (FROM ROS1)
EN_RC_TH = 1500             # Enable RC threshold (MID position = TELE mode) - FROM ROS1
DIS_RC_TH = 2011            # Disable RC threshold (DOWN position = AI mode) - FROM ROS1
EN_CD_TH = 2011             # Enable collect data threshold - FROM ROS1

# Zero/center values - FROM ROS1
ZERO_LIN_VALUE = 1501       # Center value on linear channel - FROM ROS1
ZERO_ANG_VALUE = 1501       # Center value on angular channel - FROM ROS1

# Operation mode thresholds - EXACT FROM ROS1
# NOTE: ROS1 logic is DIFFERENT from what was in ROS2!
# ROS1: DEACT=988(DOWN), NEU=1500(MID), DEV=2011(UP)
OP_MOD_DEACT_TH = 988       # DEACTIVATE ~ Turn OFF light (DOWN) - FROM ROS1
OP_MOD_NEU_TH = 1500        # NEUTRAL/DELIVERY ~ Turn ON light (MID) - FROM ROS1
OP_MOD_DEV_TH = 2011        # DEVELOPER ~ Dimmer light (UP) - FROM ROS1

OPEN_LID_TH = 2011          # Switch up ~ 2011 --> OPEN - FROM ROS1

# Velocity limits - FROM ROS1
MAX_LIN_VEL = 7             # Max Linear velocity - FROM ROS1 (was 2.8)
MAX_ANG_VEL = 0.75          # Max Angular velocity - FROM ROS1 (was 2.4)
LIN_COEF = MAX_LIN_VEL / 500.0  # Coefficient for linear velocity conversion
ANG_COEF = MAX_ANG_VEL / 500.0  # Coefficient for angular velocity conversion


class RcManagerBulldog01(Node):
    """
    Remote Control Manager for Bulldog01
    Exact port from ROS1 remote_control_node_scout.py
    """
    
    def __init__(self) -> None:
        super().__init__("remote_cmd_node_bulldog01")
        
        # Publishers
        self._rc_pub = self.create_publisher(RemoteControl, "remote_control", 1)

        # Subscribers - /rc/in from MAVROS or RC bridge
        self.create_subscription(RCIn, "/rc/in", self._remote_cb, 1)
        
        # Timer to publish remote_control at 10Hz (reduced from 30Hz to save CPU)
        # RC input rates are typically 50Hz max, 10Hz output is sufficient
        self.create_timer(0.1, self._timer_callback)  # 10Hz (was 30Hz)
        
        # Pre-allocate msg
        self._msg = RemoteControl()
        
        # State variables - EXACT FROM ROS1 remote_control_node_bulldog.py
        self.e_stop = 1           # FROM ROS1: default e_stop = 1
        self.e_stop_1 = 0         # FROM ROS1
        self.e_stop_2 = 0         # FROM ROS1 (disabled, using e_stop_1 only)
        self.en_rc = 0            # Default: RC disabled → will go to AP_MODE
        self.op_mod = 0           # Default: DEACTIVATE
        self.open_lid_cmd = 0
        self.en_collect_data = 0
        self.rm_linear = 0        # FROM ROS1
        self.rm_angular = 0       # FROM ROS1
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.direct_high_cmd = 0.0  # FROM ROS1
        
        # Track if we've received RC data
        self._rc_received = False
        self._last_rc_time = self.get_clock().now()
        
        self.get_logger().info("Bulldog01 Remote Control Node initialized")
        self.get_logger().info(f"Channel mappings: E_STP={E_STP_CH}, EN_RC={EN_RC_CH}, "
                               f"OP_MOD={OP_MOD_CH}, OPEN_LID={OPEN_LID_CH}, "
                               f"LIN_VEL={LIN_VEL_CH}, ANG_VEL={ANG_VEL_CH}")

    def _timer_callback(self) -> None:
        """
        Timer callback to publish remote_control periodically.
        If no RC input, publish default values (RC disabled, e_stop=0).
        """
        # Check if RC data is stale (>1 second)
        time_since_rc = (self.get_clock().now() - self._last_rc_time).nanoseconds / 1e9
        if time_since_rc > 1.0 and self._rc_received:
            self.get_logger().warn_throttle(self.get_clock(), 5000,
                "No RC input for >1s, using defaults (RC disabled)")
            self._rc_received = False
            # Reset to defaults when RC is lost
            self.en_rc = 0  # RC disabled → will transition to AP_MODE
            self.e_stop = 0
            self.op_mod = 2  # DEVELOPER mode by default when no RC
        
        # Always publish the current state
        self._publish_remote_command()

    def _remote_cb(self, data: RCIn) -> None:
        """
        Callback for RC input - EXACT port from ROS1 remote_control_node_bulldog.py
        """
        try:
            self._rc_received = True
            self._last_rc_time = self.get_clock().now()
            
            # --- Operation Mode --- EXACT FROM ROS1
            # SWC 3-position switch
            op_val = data.channels[OP_MOD_CH]
            if abs(op_val - OP_MOD_DEACT_TH) < AS_EQUAL:
                self.op_mod = 0  # DEACTIVATE (DOWN position ~988)
            elif abs(op_val - OP_MOD_NEU_TH) < AS_EQUAL:
                self.op_mod = 1  # NEUTRAL/DELIVERY (MID position ~1500)
            elif abs(op_val - OP_MOD_DEV_TH) < AS_EQUAL:
                self.op_mod = 2  # DEVELOPER (UP position ~2011)
            else:
                self.op_mod = 0  # Default
            
            # --- Drive Mode Switch (EN_RC_CH) - EXACT FROM ROS1 ---
            # This also determines e_stop_1
            sw_val = data.channels[EN_RC_CH]
            if abs(sw_val - E_STP_TH_2) < AS_EQUAL:
                # DOWN position (~988) = E-STOP + RC enabled
                self.e_stop_1 = 1
                self.en_rc = 1
            elif abs(sw_val - EN_RC_TH) < AS_EQUAL:
                # MID position (~1500) = Normal + RC enabled (TELE mode)
                self.e_stop_1 = 0
                self.en_rc = 1
            elif abs(sw_val - DIS_RC_TH) < AS_EQUAL:
                # UP position (~2011) = Normal + RC disabled (AI/AP mode)
                self.e_stop_1 = 0
                self.en_rc = 0
            else:
                self.e_stop_1 = 1
                self.en_rc = 1
            
            # --- Open Lid Command --- EXACT FROM ROS1
            self.open_lid_cmd = int(abs(data.channels[OPEN_LID_CH] - OPEN_LID_TH) < AS_EQUAL)
            
            # --- Enable Collect Data --- EXACT FROM ROS1
            self.en_collect_data = int(abs(data.channels[EN_CD_CH] - EN_CD_TH) < AS_EQUAL)
            
            # --- E-Stop --- EXACT FROM ROS1
            # ROS1 disables e_stop channel on RC, using e_stop_1 only
            # self.e_stop_2 = int(abs(data.channels[E_STP_CH] - E_STP_TH_2) < AS_EQUAL)
            # self.e_stop = int((self.e_stop_1 == 1) or (self.e_stop_2 == 1))
            self.e_stop = int(self.e_stop_1 == 1)  # Disable Estop channel on RC (FROM ROS1)
            
            # --- Velocity Conversion --- EXACT FROM ROS1
            self.rm_linear = data.channels[LIN_VEL_CH]
            self.rm_angular = data.channels[ANG_VEL_CH]
            self.linear_x = (self.rm_linear - ZERO_LIN_VALUE) * LIN_COEF
            self.angular_z = -(self.rm_angular - ZERO_ANG_VALUE) * ANG_COEF
            
            # Publish
            self._publish_remote_command()
            
        except Exception as e:
            self.get_logger().warn(f"Cannot receive data from RC: {e}")

    def _publish_remote_command(self) -> None:
        """Publish RemoteControl message - exact same as ROS1"""
        self._msg.header.stamp = self.get_clock().now().to_msg()
        self._msg.header.frame_id = "remote_control"
        self._msg.e_stop = self.e_stop
        self._msg.operation_mode_cmd = self.op_mod
        self._msg.enable_rc_drive_mode = self.en_rc
        self._msg.open_lid_cmd = self.open_lid_cmd
        self._msg.enable_collect_data = self.en_collect_data
        self._msg.remote_vel_cmd.linear.x = self.linear_x
        self._msg.remote_vel_cmd.angular.z = self.angular_z
        self._rc_pub.publish(self._msg)


def main() -> None:
    rclpy.init()
    node = RcManagerBulldog01()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
