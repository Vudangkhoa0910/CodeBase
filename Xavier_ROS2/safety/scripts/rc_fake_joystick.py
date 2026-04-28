#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time
from geometry_msgs.msg import Twist 
from cargobot_msgs.msg import JoystickControl, RemoteControl, MotionControl, DriveState

CONTROL_LOOP_FREQ = 50      # Hz
REMOTE_CONTROL_HZ = 50      # Hz
CRUISE_VEL = 3.0       # Constant cruise velocity

class RcFakeJoystick(Node):
    def __init__(self):
        super().__init__('rc_fake_joystick')
        
        self.subscriber = self.create_subscription(
            RemoteControl, '/remote_control', self.remote_callback, 10)
        self.fake_joystick_publisher = self.create_publisher(JoystickControl, '/joystick_control', 1)
        self.fake_motion_publisher = self.create_publisher(MotionControl, '/motion_control', 1)
        self.fake_drive_publisher = self.create_publisher(DriveState, '/drive_state', 1)

        self.remote_control_msg = RemoteControl()
        self.motion_ctr_msg = MotionControl()
        self.drive_state_msg = DriveState()
        self.joystick_control_msg = JoystickControl()

        self.drive_state_msg.drive_mode_state = self.drive_state_msg.JOYSTICK_MODE
        self.motion_ctr_msg.motion = self.motion_ctr_msg.MOVING

        self.no_new_msg = True
        self.check_time = time.time()

        # Timer for sensor data processing (still at 50 Hz for your logic)
        self.timer = self.create_timer(1.0/CONTROL_LOOP_FREQ, self.publish_fake_joystick)

    def remote_callback(self, data):
        self.remote_control_msg = data
        self.check_time = time.time()
        
    def publish_fake_joystick(self):
        self.no_new_msg = (time.time() - self.check_time) > (2*(1.0/REMOTE_CONTROL_HZ))
        if self.no_new_msg:
            self.joystick_control_msg.joystick_vel_cmd.linear.x = 0.0
            self.joystick_control_msg.joystick_vel_cmd.angular.z = 0.0
        else:
            if (self.remote_control_msg.operation_mode_cmd == 2) and (self.remote_control_msg.enable_rc_drive_mode == 0) and (self.remote_control_msg.e_stop == 0):
                if self.remote_control_msg.enable_collect_data == 1:
                    self.joystick_control_msg.joystick_vel_cmd.linear.x = CRUISE_VEL
                    self.joystick_control_msg.joystick_vel_cmd.angular.z = self.remote_control_msg.remote_vel_cmd.angular.z
                else:
                    self.joystick_control_msg.joystick_vel_cmd = self.remote_control_msg.remote_vel_cmd
            else:
                self.joystick_control_msg.joystick_vel_cmd.linear.x = 0.0
                self.joystick_control_msg.joystick_vel_cmd.angular.z = 0.0

        self.fake_joystick_publisher.publish(self.joystick_control_msg)
        self.fake_drive_publisher.publish(self.drive_state_msg)
        self.fake_motion_publisher.publish(self.motion_ctr_msg)
        print(self.joystick_control_msg)
        print()

def main(args=None):
    rclpy.init(args=args)
    rc_fake_joystick = RcFakeJoystick()
    
    try:
        rclpy.spin(rc_fake_joystick)
    except KeyboardInterrupt:
        pass
    finally:
        rc_fake_joystick.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 