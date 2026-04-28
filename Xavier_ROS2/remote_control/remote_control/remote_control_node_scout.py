"""
remote_control_node_scout.py – ROS 2 Humble port
"""
import rclpy
from rclpy.node import Node

from cargobot_msgs.msg import RCIn
from cargobot_msgs.msg import RemoteControl

AS_EQUAL = 20         # The values oscillate in range +/- 20 are considered as equal

E_STP_CH = 11               # Emergency Stop
EN_RC_CH = 4                # ENABLE_AUTONOMOUS switch on channel 7 (SWB)
OP_MOD_CH = 5               # OPERATION_MODE selection on channel (SWC)
OPEN_LID_CH = 7             # Control open lid
LIN_VEL_CH = 1              # Linear velocity is on channel 1 (left joystick forward/reverse)
ANG_VEL_CH = 2              # Angular velocity is on channel 3 (right joystick left/right)
EN_CD_CH = 6                # Enable Collect data on channel 4 (left-below switch)

# High command change by control the left joystick
DIR_HIGH_CMD_LEFT_CH = 9
DIR_HIGH_CMD_RIGHT_CH = 10

E_STP_TH_1 = 2011
E_STP_TH_2 = 988
EN_RC_TH = 1500
DIS_RC_TH = 2011
EN_CD_TH = 2011
DIR_HIGH_CMD_LEFT_TH = 2011
DIR_HIGH_CMD_RIGHT_TH = 2011

ZERO_LIN_VALUE = 1497       # Min value on channel 1
ZERO_ANG_VALUE = 1499       # Middel/Balance value on channel 3
TURN_LEFT_VALUE = 1         # Turn left command (int8)
TURN_RIGHT_VALUE = -1       # Turn right command (int8)

OP_MOD_DEACT_TH = 2011      # DEACTIAVTE ~ Turn OFF light
OP_MOD_NEU_TH = 1500        # NEUTRAL ~ Turn ON light
OP_MOD_DEV_TH = 988         # DEACTIAVTE ~ Dimmer light

OPEN_LID_TH = 2011                  # Switch up ~ 2015 --> OPEN
MAX_LIN_VEL = 7.8                   # Max Linear velocity when using remote control is 2.97 get from /odom new: 2.8
MAX_ANG_VEL = 0.75                  # Max Angular velocity when using remote control is 0.85 get from /odom new: 2.4
LIN_COEF = MAX_LIN_VEL / 500.0      # Coefficient for conversion from remote value to linear velocity value
ANG_COEF = MAX_ANG_VEL / 500.0      # Coefficient for conversion from remote value to angular velocity value


class RcManager(Node):
    def __init__(self) -> None:
        super().__init__("remote_cmd_node")
        self._rc_pub = self.create_publisher(RemoteControl, "remote_control", 10)
        # self.create_subscription(RCIn, "mavros/rc/in",self._remote_cb, 10)
        self.create_subscription(RCIn, "/rc/in",self._remote_cb, 10)

        # pre-allocate msg to save time
        self._msg = RemoteControl()

    # ------------------------------------------------------------------
    def _remote_cb(self, data: RCIn) -> None:
        # --- operation-mode switch ------------------------------------
        # Mapping (OperationState.msg definition):
        # - 2011 (top position)    -> 0 (DEACTIVATE)
        # - 1500 (middle position) -> 3 (DELIVERY)
        # - 988  (bottom position) -> 2 (DEVELOPER)
        op_val = data.channels[OP_MOD_CH]
        if abs(op_val - 2011) < AS_EQUAL:
            self._msg.operation_mode_cmd = 0  # DEACTIVATE
        elif abs(op_val - 1500) < AS_EQUAL:
            self._msg.operation_mode_cmd = 3  # DELIVERY
        elif abs(op_val - 988) < AS_EQUAL:
            self._msg.operation_mode_cmd = 2  # DEVELOPER
        else:
            self._msg.operation_mode_cmd = 0  # Default to DEACTIVATE if unknown

        # --- drive-enable switch --------------------------------------
        sw_val = data.channels[EN_RC_CH]
        e_stop_1 = abs(sw_val - E_STP_TH_1) < AS_EQUAL
        en_rc    = abs(sw_val - EN_RC_TH)  < AS_EQUAL
        dis_rc   = abs(sw_val - DIS_RC_TH) < AS_EQUAL
        self._msg.enable_rc_drive_mode = 1 if en_rc else 0
        # TEMPORARILY DISABLE E-STOP CHECK - Always set to 0
        self._msg.e_stop = 0
        # self._msg.e_stop = int(e_stop_1 or
        #                        abs(data.channels[E_STP_CH]-E_STP_TH_2) < AS_EQUAL)

        # --- lid / data collection commands ---------------------------
        self._msg.open_lid_cmd       = int(abs(data.channels[OPEN_LID_CH]-2014) < AS_EQUAL)
        self._msg.enable_collect_data= int(abs(data.channels[EN_CD_CH]  -EN_CD_TH) < AS_EQUAL)

        # --- velocity conversion --------------------------------------
        lin_raw = data.channels[LIN_VEL_CH]  - ZERO_LIN_VALUE
        ang_raw = data.channels[ANG_VEL_CH]  - ZERO_ANG_VALUE
        self._msg.remote_vel_cmd.linear.x  =  lin_raw * LIN_COEF
        self._msg.remote_vel_cmd.angular.z = -ang_raw * ANG_COEF

        # publish -------------------------------------------------------
        self._rc_pub.publish(self._msg)

def main() -> None:
    rclpy.init()
    node = RcManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
