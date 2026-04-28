#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
"""
Drive Source Manager Node - ROS2 Port for Bulldog01
Ported from ROS1 drive_source_manager package
"""
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int8, Header
from geometry_msgs.msg import Twist
from cargobot_msgs.msg import (
    RemoteControl, JoystickControl, LaneFollowing, 
    DriveSourceState, SupervisorCommand, DriveState
)

# Import core class (will be in same directory)
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dsm_core import DriveSourceManager


class DriveSourceManagerNode(Node):
    """ROS2 Node for Drive Source Manager"""
    
    def __init__(self):
        super().__init__('drive_source_manager')
        
        # Declare and get parameters
        self.declare_parameter('HOLD_AI_GRACE', 5.0)
        self.declare_parameter('RC_TIMEOUT', 2.0)
        self.declare_parameter('TELE_TIMEOUT', 1.0)
        self.declare_parameter('AI_WATCHDOG', 0.2)
        self.declare_parameter('MCU_SYNC_WINDOW_MS', 0.3)
        self.declare_parameter('MCU_SYNC_TIMEOUT_MS', 1.0)
        self.declare_parameter('SWITCH_DEBOUNCE_MS', 0.1)
        self.declare_parameter('MIN_RC_FREQ', 15.0)
        self.declare_parameter('MIN_TELE_FREQ', 15.0)
        self.declare_parameter('MIN_AI_FREQ', 5.0)
        self.declare_parameter('is_pub_legacy_topic', True)
        
        self.configs = {
            'HOLD_AI_GRACE': self.get_parameter('HOLD_AI_GRACE').value,
            'RC_TIMEOUT': self.get_parameter('RC_TIMEOUT').value,
            'TELE_TIMEOUT': self.get_parameter('TELE_TIMEOUT').value,
            'AI_WATCHDOG': self.get_parameter('AI_WATCHDOG').value,
            'MCU_SYNC_WINDOW_MS': self.get_parameter('MCU_SYNC_WINDOW_MS').value,
            'MCU_SYNC_TIMEOUT_MS': self.get_parameter('MCU_SYNC_TIMEOUT_MS').value,
            'SWITCH_DEBOUNCE_MS': self.get_parameter('SWITCH_DEBOUNCE_MS').value,
            'MIN_RC_FREQ': self.get_parameter('MIN_RC_FREQ').value,
            'MIN_TELE_FREQ': self.get_parameter('MIN_TELE_FREQ').value,
            'MIN_AI_FREQ': self.get_parameter('MIN_AI_FREQ').value,
        }
        self.is_pub_legacy_topic = self.get_parameter('is_pub_legacy_topic').value
        
        # Initialize DSM core
        self.dsm = DriveSourceManager(self.configs, logger=self.get_logger())
        
        # State storage
        self.state = {
            'rc_msg': None,
            'joy_msg': None,
            'lane_msg': None,
            'web_ready': False,
            'supervisor_cmd': None,
            'last_rc_stamp': 0.0,
            'last_tele_stamp': 0.0,
            'last_ai_stamp': 0.0,
            'rc_timestamps': [],
            'tele_timestamps': [],
            'ai_timestamps': [],
        }
        
        # Subscribers
        self.rc_sub = self.create_subscription(
            RemoteControl, '/remote_control', self.rc_cb, 1)
        self.joy_sub = self.create_subscription(
            JoystickControl, '/joystick_control', self.joy_cb, 1)
        self.lane_sub = self.create_subscription(
            LaneFollowing, '/lane_follow_cmd', self.lane_cb, 1)
        self.web_sub = self.create_subscription(
            Bool, '/web_control_ready', self.web_ready_cb, 1)
        self.supervisor_sub = self.create_subscription(
            SupervisorCommand, '/supervisor_command', self.supervisor_command_cb, 1)
        
        # Publishers
        self.state_pub = self.create_publisher(DriveSourceState, '/drive_source_state', 10)
        
        if self.is_pub_legacy_topic:
            self.legacy_state_pub = self.create_publisher(DriveState, '/drive_state', 10)
        else:
            self.legacy_state_pub = None
        
        # Timer for main loop - reduced from 50Hz to 20Hz for CPU optimization
        # 20Hz is sufficient for drive source management reactions
        self.timer = self.create_timer(0.05, self.main_loop)  # 20 Hz (was 50Hz)
        self.log_counter = 0
        
        self.get_logger().info('Drive Source Manager Node started')
    
    # Callbacks
    def rc_cb(self, msg):
        self.state['rc_msg'] = msg
        current_time = self.get_clock().now().nanoseconds / 1e9
        self.state['rc_timestamps'].append(current_time)
    
    def joy_cb(self, msg):
        self.state['joy_msg'] = msg
        current_time = self.get_clock().now().nanoseconds / 1e9
        self.state['tele_timestamps'].append(current_time)
    
    def lane_cb(self, msg):
        self.state['lane_msg'] = msg
        current_time = self.get_clock().now().nanoseconds / 1e9
        self.state['ai_timestamps'].append(current_time)
    
    def web_ready_cb(self, msg):
        self.state['web_ready'] = msg.data
    
    def supervisor_command_cb(self, msg):
        self.state['supervisor_cmd'] = msg
    
    def compute_ready_statuses(self, freqs=None):
        """Compute ready status for each source"""
        now = self.get_clock().now().nanoseconds / 1e9
        
        # Timeout-based ready checks
        rc_timeout_ok = (self.state['rc_msg'] is not None and 
                        (now - self.state['last_rc_stamp'] < self.configs['RC_TIMEOUT']))
        tele_timeout_ok = (self.state['joy_msg'] is not None and 
                          (now - self.state['last_tele_stamp'] < self.configs['TELE_TIMEOUT']))
        ai_timeout_ok = (self.state['lane_msg'] is not None and 
                        (now - self.state['last_ai_stamp'] < self.configs['AI_WATCHDOG']))
        
        # Frequency-based ready checks
        if freqs is not None:
            rc_freq_ok = freqs['rc'] >= self.configs['MIN_RC_FREQ']
            tele_freq_ok = freqs['tele'] >= self.configs['MIN_TELE_FREQ']
            ai_freq_ok = freqs['ai'] >= self.configs['MIN_AI_FREQ']
            
            rc_ready = rc_timeout_ok and rc_freq_ok
            tele_ready = tele_timeout_ok and tele_freq_ok
            ai_ready = ai_timeout_ok and ai_freq_ok
        else:
            rc_ready = rc_timeout_ok
            tele_ready = tele_timeout_ok
            ai_ready = ai_timeout_ok
        
        web_ready = self.state['web_ready']
        
        # RC switch state
        if self.state['rc_msg'] is None or self.state['rc_msg'].enable_rc_drive_mode == 1:
            rc_switch = "RC"
        else:
            rc_switch = "SERIAL"
        
        # Tele operator enable state
        if self.state['joy_msg'] is not None:
            if self.state['joy_msg'].enable_joy_drive_mode == 1:
                tele_op_en = "TELE"
            elif self.state['joy_msg'].enable_joy_drive_mode == 2:
                tele_op_en = "HOLD"
            else:  # 0 or other values
                tele_op_en = "AI"
        else:
            tele_op_en = "HOLD"
        
        return {
            'rc_ready': rc_ready,
            'tele_ready': tele_ready,
            'ai_ready': ai_ready,
            'web_ready': web_ready,
            'rc_switch': rc_switch,
            'tele_op_en': tele_op_en
        }
    
    def check_topic_frequency(self, now):
        """Calculate frequency by counting messages in 1-second window"""
        
        def count_messages_in_window(timestamps, current_time, window_size=1.0):
            cutoff_time = current_time - window_size
            recent_timestamps = [t for t in timestamps if t >= cutoff_time]
            timestamps[:] = recent_timestamps
            return len(recent_timestamps)
        
        freqs = {}
        
        # RC frequency
        rc_count = count_messages_in_window(self.state['rc_timestamps'], now)
        freqs['rc'] = float(rc_count)
        
        # Tele frequency
        tele_count = count_messages_in_window(self.state['tele_timestamps'], now)
        freqs['tele'] = float(tele_count)
        
        # AI frequency
        ai_count = count_messages_in_window(self.state['ai_timestamps'], now)
        freqs['ai'] = float(ai_count)
        
        # Update last timestamps
        if self.state['rc_msg'] is not None:
            self.state['last_rc_stamp'] = now
        if self.state['joy_msg'] is not None:
            self.state['last_tele_stamp'] = now
        if self.state['lane_msg'] is not None:
            self.state['last_ai_stamp'] = now
        
        # Reset frequencies if messages are too old
        if self.state['last_rc_stamp'] > 0 and now - self.state['last_rc_stamp'] >= self.configs['RC_TIMEOUT']:
            freqs['rc'] = 0.0
        if self.state['last_tele_stamp'] > 0 and now - self.state['last_tele_stamp'] >= self.configs['TELE_TIMEOUT']:
            freqs['tele'] = 0.0
        if self.state['last_ai_stamp'] > 0 and now - self.state['last_ai_stamp'] >= self.configs['AI_WATCHDOG']:
            freqs['ai'] = 0.0
        
        return freqs
    
    def get_ready_sources(self, rc_ready, tele_ready, ai_ready, web_ready):
        """Return array of ready source mode names"""
        sources = []
        if rc_ready:
            sources.append("RC_DIRECT")
        if tele_ready:
            sources.append("SERIAL_TELE")
        if ai_ready:
            sources.append("SERIAL_AI")
        if web_ready:
            sources.append("SUP_WEB")
        return sources
    
    def get_active_flags(self, rc_ready, tele_ready, ai_ready, web_ready, 
                         rc_switch, tele_op_en, sup_ovr_flag, sup_desired_mode, sup_reason=""):
        """Return array of active flags as strings"""
        flags = [
            f"RC_READY={rc_ready}",
            f"TELE_READY={tele_ready}",
            f"AI_READY={ai_ready}",
            f"WEB_READY={web_ready}",
            f"RC_SWITCH={rc_switch}",
            f"TELE_OP_EN={tele_op_en}",
        ]
        
        if sup_ovr_flag:
            flags.append("SUPERVISOR_OVERRIDE=True")
            if sup_desired_mode:
                flags.append(f"SUP_DESIRED_MODE={sup_desired_mode}")
            if sup_reason:
                flags.append(f"SUP_REASON={sup_reason}")
        else:
            flags.append("SUPERVISOR_OVERRIDE=False")
        
        return flags
    
    def map_drive_source_to_mode_state(self, current_mode):
        """Map drive source to drive_mode_state for legacy DriveState message"""
        # DriveState constants:
        # RC_MODE = 0, TELE_MODE = 1, AP_MODE = 2, JOYSTICK_MODE = 3
        
        mode_map = {
            "NO_SOURCE_AVAIL": 0,  # RC_MODE
            "RC_DIRECT": 0,         # RC_MODE
            "SERIAL_HOLD": 0,       # RC_MODE (hold = stop)
            "SERIAL_TELE": 3,       # JOYSTICK_MODE (tele = joystick from server)
            "SERIAL_AI": 2,         # AP_MODE
            "SUP_WEB": 3,           # JOYSTICK_MODE
        }
        return mode_map.get(current_mode, 0)
    
    def main_loop(self):
        """Main update loop"""
        now = self.get_clock().now().nanoseconds / 1e9
        freqs = self.check_topic_frequency(now)
        statuses = self.compute_ready_statuses(freqs)
        
        rc_ready = statuses['rc_ready']
        tele_ready = statuses['tele_ready']
        ai_ready = statuses['ai_ready']
        web_ready = statuses['web_ready']
        rc_switch = statuses['rc_switch']
        tele_op_en = statuses['tele_op_en'] or "AI"
        
        # Extract supervisor command
        if self.state['supervisor_cmd'] is not None:
            sup_ovr_flag = self.state['supervisor_cmd'].override_active
            sup_desired_mode = self.state['supervisor_cmd'].desired_mode if sup_ovr_flag else None
            sup_reason = self.state['supervisor_cmd'].reason
        else:
            sup_ovr_flag = False
            sup_desired_mode = None
            sup_reason = ""
        
        # Update DSM state machine
        current_mode, cmd = self.dsm.update(
            rc_ready, tele_ready, ai_ready, rc_switch, tele_op_en,
            web_ready, sup_ovr_flag, sup_desired_mode
        )
        
        # Publish DriveSourceState
        state_msg = DriveSourceState()
        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.header.frame_id = "drive_source_manager"
        state_msg.current_mode = self.dsm.current_mode
        state_msg.previous_mode = self.dsm.previous_mode
        state_msg.ready_sources = self.get_ready_sources(rc_ready, tele_ready, ai_ready, web_ready)
        state_msg.flags = self.get_active_flags(
            rc_ready, tele_ready, ai_ready, web_ready,
            rc_switch, tele_op_en, sup_ovr_flag, sup_desired_mode, sup_reason
        )
        state_msg.reason = self.dsm.last_transition_reason
        self.state_pub.publish(state_msg)
        
        # Publish legacy DriveState message if enabled
        if self.is_pub_legacy_topic and self.legacy_state_pub is not None:
            legacy_msg = DriveState()
            legacy_msg.drive_mode_state = self.map_drive_source_to_mode_state(current_mode)
            legacy_msg.drive_joy_ready = 1 if tele_ready else 0
            legacy_msg.drive_ap_ready = 1 if ai_ready else 0
            legacy_msg.drive_tele_ready = 0  # Not used in legacy
            self.legacy_state_pub.publish(legacy_msg)
        
        # Log status periodically
        self.log_counter += 1
        if self.log_counter % 250 == 0:  # Every 2.5s at 100 Hz
            self.get_logger().info(
                f"Ready: RC={rc_ready}, Tele={tele_ready}, AI={ai_ready}, Web={web_ready}"
            )
            self.get_logger().info(
                f"Freq: RC={freqs['rc']:.1f}Hz, Tele={freqs['tele']:.1f}Hz, AI={freqs['ai']:.1f}Hz"
            )
            self.get_logger().info(f"Mode: {current_mode}, Switch: {rc_switch}, TeleOp: {tele_op_en}")


def main(args=None):
    rclpy.init(args=args)
    node = DriveSourceManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
