#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Drive Source Manager Core - ROS2 Port for Bulldog01
Ported from ROS1 drive_source_manager package
"""
import time
import rclpy
from rclpy.node import Node


class DriveSourceManager:
    """Core state machine for drive source management"""
    
    # Mode names as strings
    RC_DIRECT = "RC_DIRECT"
    SERIAL_HOLD = "SERIAL_HOLD"
    SERIAL_TELE = "SERIAL_TELE"
    SERIAL_AI = "SERIAL_AI"
    SUP_WEB = "SUP_WEB"
    NO_SOURCE_AVAIL = "NO_SOURCE_AVAIL"

    def __init__(self, configs, logger=None):
        self.configs = configs
        self.configs.setdefault('MCU_SYNC_WINDOW_MS', 0.3)
        self.configs.setdefault('MCU_SYNC_TIMEOUT_MS', 1.0)
        self.configs.setdefault('SWITCH_DEBOUNCE_MS', 0.1)
        self.current_mode = self.NO_SOURCE_AVAIL
        self.previous_mode = self.NO_SOURCE_AVAIL
        self.last_transition_reason = "System startup"
        self.sup_ovr_flag = False
        self.sup_desired_mode = None
        self.hold_start_time = None
        self.logger = logger

    def log_info(self, msg):
        if self.logger:
            self.logger.info(msg)
        else:
            print(msg)

    def update_state(self, new_mode, reason):
        """Update the current state and track transition reason"""
        if new_mode != self.current_mode:
            self.previous_mode = self.current_mode
            self.current_mode = new_mode
            self.last_transition_reason = reason
            self.log_info(f"State transition: {self.previous_mode} -> {self.current_mode}. Reason: {reason}")

    def normal_transitions(self, rc_ready, tele_ready, ai_ready, rc_switch, tele_op_en):
        now = time.time()
        
        if self.current_mode == self.RC_DIRECT:
            if rc_ready and rc_switch == "SERIAL" and (tele_ready or ai_ready):
                self.update_state(self.SERIAL_HOLD, "RC switch changed to SERIAL")
            elif not rc_ready and (tele_ready or ai_ready):
                self.update_state(self.SERIAL_HOLD, "RC signal lost after timeout")
            elif not rc_ready and not tele_ready and not ai_ready:
                self.update_state(self.NO_SOURCE_AVAIL, "RC lost and no serial sources available")

        elif self.current_mode == self.SERIAL_HOLD:
            if rc_ready and rc_switch == "RC":
                self.update_state(self.RC_DIRECT, "RC takeover - switch set to RC")
                self.hold_start_time = None
            elif tele_ready and tele_op_en == 'TELE':
                self.update_state(self.SERIAL_TELE, "Tele ready and operator selected TELE")
                self.hold_start_time = None
            elif ai_ready and tele_ready and tele_op_en == 'AI':
                self.update_state(self.SERIAL_AI, "AI ready and operator selected AI")
                self.hold_start_time = None
            elif not tele_ready and ai_ready:
                # Grace period logic: TELE_READY=False AND AI_READY=True
                if self.hold_start_time is None:
                    self.hold_start_time = now
                    self.log_info(f"Starting HOLD_AI_GRACE timer: {self.configs['HOLD_AI_GRACE']:.2f} seconds")
                elif now - self.hold_start_time >= self.configs['HOLD_AI_GRACE']:
                    self.update_state(self.SERIAL_AI, "AI grace period expired, auto-switching to AI")
                    self.hold_start_time = None
                    self.log_info("HOLD_AI_GRACE expired, transitioning to SERIAL_AI")
            elif not tele_ready and not ai_ready:
                self.update_state(self.NO_SOURCE_AVAIL, "All serial sources lost")
                self.hold_start_time = None
            else:
                # Cancel grace timer if TELE_READY=True or TELE_OP_EN=TELE
                if tele_ready or tele_op_en == 'TELE':
                    if self.hold_start_time is not None:
                        self.log_info("Cancelling HOLD_AI_GRACE timer due to TELE conditions")
                    self.hold_start_time = None

        elif self.current_mode == self.SERIAL_TELE:
            if tele_ready and tele_op_en == 'HOLD':
                self.update_state(self.SERIAL_HOLD, "Operator requested HOLD")
            elif ai_ready and tele_op_en == 'AI':
                self.update_state(self.SERIAL_AI, "Operator switched to AI")
            elif not ai_ready and tele_op_en == 'AI':
                self.update_state(self.SERIAL_HOLD, "Operator switched to AI but AI is not ready")
            elif rc_ready and rc_switch == "RC":
                self.update_state(self.RC_DIRECT, "RC takeover - switch set to RC")
            elif not tele_ready and ai_ready:
                # Grace period logic
                if self.hold_start_time is None:
                    self.hold_start_time = now
                    self.log_info(f"Starting HOLD_AI_GRACE timer: {self.configs['HOLD_AI_GRACE']:.2f} seconds")
                elif now - self.hold_start_time >= self.configs['HOLD_AI_GRACE']:
                    self.update_state(self.SERIAL_AI, "AI grace period expired, auto-switching to AI")
                    self.hold_start_time = None

        elif self.current_mode == self.SERIAL_AI:
            if tele_ready and tele_op_en == 'HOLD':
                self.update_state(self.SERIAL_HOLD, "Operator requested HOLD")
            elif tele_ready and tele_op_en == 'TELE':
                self.update_state(self.SERIAL_TELE, "Human takeover - operator selected TELE")
            elif rc_ready and rc_switch == "RC":
                self.update_state(self.RC_DIRECT, "RC takeover - switch set to RC")
            elif not ai_ready:
                self.update_state(self.SERIAL_HOLD, "AI signal lost")
            elif not tele_ready and ai_ready:
                self.update_state(self.SERIAL_HOLD, "AI ready but Tele signal lost")

        elif self.current_mode == self.NO_SOURCE_AVAIL:
            if rc_ready and rc_switch == "RC":
                self.update_state(self.RC_DIRECT, "RC available and switch set to RC")
            elif rc_ready and rc_switch == "SERIAL" and (tele_ready or ai_ready):
                self.update_state(self.SERIAL_HOLD, "RC switch set to SERIAL, sources available")
            elif not rc_ready and (tele_ready or ai_ready):
                self.update_state(self.SERIAL_HOLD, "RC lost, falling back to serial sources")

        cmd = "DBW_STOP" if self.current_mode in [self.SERIAL_HOLD, self.NO_SOURCE_AVAIL] else "FORWARD_CMD"
        return self.current_mode, cmd

    def handle_override(self, sup_desired_mode, rc_ready, tele_ready, ai_ready, web_ready):
        """Handle supervisor override commands"""
        if sup_desired_mode == self.RC_DIRECT and rc_ready:
            self.update_state(self.RC_DIRECT, f"Supervisor selected mode {sup_desired_mode}")
        elif sup_desired_mode == self.SERIAL_TELE and tele_ready:
            self.update_state(self.SERIAL_TELE, f"Supervisor selected mode {sup_desired_mode}")
        elif sup_desired_mode == self.SERIAL_AI and ai_ready:
            self.update_state(self.SERIAL_AI, f"Supervisor selected mode {sup_desired_mode}")
        elif sup_desired_mode == self.SUP_WEB and web_ready:
            self.update_state(self.SUP_WEB, f"Supervisor selected mode {sup_desired_mode}")
        else:
            self.update_state(self.SERIAL_HOLD, f"Supervisor selected unavailable mode {sup_desired_mode}, fallback to HOLD")
            self.log_info(f"Invalid override mode {sup_desired_mode} selected; not ready. Falling back to SERIAL_HOLD.")

    def update(self, rc_ready, tele_ready, ai_ready, rc_switch, tele_op_en, web_ready, sup_ovr_flag, sup_desired_mode):
        """Main update function - call this every loop iteration"""
        prev_flag = self.sup_ovr_flag
        self.sup_ovr_flag = sup_ovr_flag
        
        if self.sup_ovr_flag:
            if sup_desired_mode is not None:
                self.handle_override(sup_desired_mode, rc_ready, tele_ready, ai_ready, web_ready)
            cmd = "DBW_STOP" if self.current_mode in [self.SERIAL_HOLD, self.NO_SOURCE_AVAIL] else "FORWARD_CMD"
            return self.current_mode, cmd
        else:
            if prev_flag:  # Override just released
                is_valid = False
                if self.current_mode == self.RC_DIRECT:
                    is_valid = rc_ready and rc_switch == "RC"
                elif self.current_mode == self.SERIAL_TELE:
                    is_valid = tele_ready
                elif self.current_mode == self.SERIAL_AI:
                    is_valid = ai_ready
                elif self.current_mode == self.SUP_WEB:
                    is_valid = web_ready
                if self.current_mode in [self.SERIAL_HOLD, self.NO_SOURCE_AVAIL]:
                    is_valid = True
                if not is_valid:
                    self.last_transition_reason = "Supervisor override released, resuming normal operation"
                    return self.normal_transitions(rc_ready, tele_ready, ai_ready, rc_switch, tele_op_en)
                else:
                    self.last_transition_reason = "Supervisor override released"
                    cmd = "DBW_STOP" if self.current_mode in [self.SERIAL_HOLD, self.NO_SOURCE_AVAIL] else "FORWARD_CMD"
                    return self.current_mode, cmd
            else:
                return self.normal_transitions(rc_ready, tele_ready, ai_ready, rc_switch, tele_op_en)
