#!/usr/bin/env python3
"""
Safety Manager Node

Maps health_status to safety_status using tier-based rules:
- ERROR (Tier 1) → E_STOP (0% speed)
- WARNING (Tier 2) → DEGRADED (50% speed)
- WARNING (Tier 3) → NORMAL (100% speed)
- HEALTHY → NORMAL (100% speed)

Includes watchdog timeout protection (2s).
"""

import rclpy
from rclpy.node import Node
from cargobot_msgs.msg import HealthStatus, SafetyStatus
import csv
from datetime import datetime
import os


class SafetyManagerNode(Node):
    # Tier 1 devices (CRITICAL - ERROR causes E_STOP)
    TIER1_DEVICES = [
        'LiDAR_Front_Up', 'LiDAR_Front_Left',
        'Sonar_Back', 'Motor'
    ]
    
    # Tier 2 devices (IMPORTANT - WARNING causes DEGRADED)
    TIER2_DEVICES = [
        'Sonar_Front', 'Sonar_Left', 'Sonar_Right',
        'Battery'
    ]
    
    # Tier 3 devices (OPTIONAL - WARNING doesn't affect speed)
    TIER3_DEVICES = ['IMU', 'GPS']
    
    def __init__(self):
        super().__init__('safety_manager_node')
        
        self.get_logger().info('Initializing Safety Manager...')
        
        # Subscriber
        self.health_sub = self.create_subscription(
            HealthStatus,
            '/health_status',
            self.health_callback,
            10
        )
        
        # Publisher
        self.safety_pub = self.create_publisher(
            SafetyStatus,
            '/safety_status',
            10
        )
        
        # Watchdog timer (2s timeout)
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_callback)
        self.last_health_time = self.get_clock().now()
        self.watchdog_timeout = 2.0  # seconds
        
        # Current safety state
        self.current_safety_status = SafetyStatus.INITIALIZING
        self.last_logged_devices = {'error': [], 'warning': []}
        
        # CSV logging with organized directory structure
        # logs/safety_status/DD_MM_YYYY/HH_MM_SS.csv
        now = datetime.now()
        date_dir = now.strftime('%d_%m_%Y')
        log_dir = f'/docker_volume/ros2_ws/logs/safety_status/{date_dir}'
        os.makedirs(log_dir, exist_ok=True)
        
        time_str = now.strftime('%H_%M_%S')
        csv_path = f'{log_dir}/{time_str}.csv'
        self.csv_file = open(csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'timestamp', 'status', 'can_drive', 'can_auto', 
            'max_speed_factor', 'require_manual_reset', 'health_status',
            'tier1_errors', 'tier2_warnings', 'tier3_warnings'
        ])
        self.csv_file.flush()
        self.get_logger().info(f'CSV logging to: {csv_path}')
        
        self.get_logger().info('Safety Manager initialized successfully')
    
    def __del__(self):
        """Close CSV file on cleanup"""
        if hasattr(self, 'csv_file') and self.csv_file:
            self.csv_file.close()
    
    def health_callback(self, msg: HealthStatus):
        """Map health_status to safety_status"""
        self.last_health_time = self.get_clock().now()
        
        safety_msg = SafetyStatus()
        safety_msg.header.stamp = self.get_clock().now().to_msg()
        safety_msg.header.frame_id = 'safety_manager'
        safety_msg.health_status = msg.status
        
        # Cascade logic: ERROR > Tier 2 WARNING > Tier 3 WARNING > HEALTHY
        if msg.status == HealthStatus.ERROR:
            # Check if Tier 1 device caused error
            has_tier1_error = any(dev in self.TIER1_DEVICES for dev in msg.error_devices)
            
            if has_tier1_error:
                # Tier 1 ERROR → E_STOP
                safety_msg.status = SafetyStatus.E_STOP
                safety_msg.can_drive = False
                safety_msg.can_auto = False
                safety_msg.max_speed_factor = 0.0
                safety_msg.require_manual_reset = True
                
                # Only log if device list changed
                if set(msg.error_devices) != set(self.last_logged_devices['error']):
                    self.get_logger().warn(
                        f'E_STOP: Tier 1 device error - {msg.error_devices}'
                    )
                    self.last_logged_devices['error'] = list(msg.error_devices)
        
        elif msg.status == HealthStatus.WARNING:
            # Check if Tier 2 device caused warning
            has_tier2_warning = any(dev in self.TIER2_DEVICES for dev in msg.warning_devices)
            
            if has_tier2_warning:
                # Tier 2 WARNING → DEGRADED (50% speed)
                safety_msg.status = SafetyStatus.DEGRADED_SAFE
                safety_msg.can_drive = True
                safety_msg.can_auto = True
                safety_msg.max_speed_factor = 0.5
                safety_msg.require_manual_reset = False
                
                # Only log if device list changed
                if set(msg.warning_devices) != set(self.last_logged_devices['warning']):
                    self.get_logger().warn(
                        f'DEGRADED: Tier 2 warning - {msg.warning_devices}'
                    )
                    self.last_logged_devices['warning'] = list(msg.warning_devices)
            else:
                # Tier 3 WARNING → NORMAL (100% speed, no impact)
                safety_msg.status = SafetyStatus.NORMAL
                safety_msg.can_drive = True
                safety_msg.can_auto = True
                safety_msg.max_speed_factor = 1.0
                safety_msg.require_manual_reset = False
                
                # Only log if device list changed
                if set(msg.warning_devices) != set(self.last_logged_devices['warning']):
                    self.get_logger().info(
                        f'NORMAL: Tier 3 warning only - {msg.warning_devices}'
                    )
                    self.last_logged_devices['warning'] = list(msg.warning_devices)
        
        else:  # HEALTHY
            # All devices OK → NORMAL
            safety_msg.status = SafetyStatus.NORMAL
            safety_msg.can_drive = True
            safety_msg.can_auto = True
            safety_msg.max_speed_factor = 1.0
            safety_msg.require_manual_reset = False
        
        # Log state transitions
        if safety_msg.status != self.current_safety_status:
            self.get_logger().info(
                f'Safety state transition: {self.current_safety_status} → {safety_msg.status}'
            )
            self.current_safety_status = safety_msg.status
        
        # Log to CSV
        self.log_to_csv(safety_msg, msg)
        
        self.safety_pub.publish(safety_msg)
    
    def log_to_csv(self, safety_msg: SafetyStatus, health_msg: HealthStatus):
        """Log safety status to CSV file"""
        from datetime import datetime, timezone, timedelta
        
        # Convert ROS timestamp to Vietnam time (GMT+7)
        unix_timestamp = safety_msg.header.stamp.sec + safety_msg.header.stamp.nanosec * 1e-9
        dt_utc = datetime.fromtimestamp(unix_timestamp, tz=timezone.utc)
        dt_vn = dt_utc.astimezone(timezone(timedelta(hours=7)))
        timestamp_str = dt_vn.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        
        # Categorize devices by tier
        tier1_errors = [d for d in health_msg.error_devices if d in self.TIER1_DEVICES]
        tier2_warnings = [d for d in health_msg.warning_devices if d in self.TIER2_DEVICES]
        tier3_warnings = [d for d in health_msg.warning_devices if d in self.TIER3_DEVICES]
        
        self.csv_writer.writerow([
            timestamp_str,
            safety_msg.status,
            safety_msg.can_drive,
            safety_msg.can_auto,
            f'{safety_msg.max_speed_factor:.2f}',
            safety_msg.require_manual_reset,
            health_msg.status,
            '|'.join(tier1_errors) if tier1_errors else '',
            '|'.join(tier2_warnings) if tier2_warnings else '',
            '|'.join(tier3_warnings) if tier3_warnings else ''
        ])
        self.csv_file.flush()
    
    def watchdog_callback(self):
        """Watchdog timer - trigger E_STOP if no health_status received"""
        now = self.get_clock().now()
        elapsed = (now - self.last_health_time).nanoseconds / 1e9
        
        if elapsed > self.watchdog_timeout:
            # No health_status for >2s → E_STOP
            safety_msg = SafetyStatus()
            safety_msg.header.stamp = now.to_msg()
            safety_msg.header.frame_id = 'safety_manager'
            safety_msg.status = SafetyStatus.E_STOP
            safety_msg.can_drive = False
            safety_msg.can_auto = False
            safety_msg.max_speed_factor = 0.0
            safety_msg.require_manual_reset = True
            safety_msg.health_status = HealthStatus.ERROR
            
            if self.current_safety_status != SafetyStatus.E_STOP:
                self.get_logger().error(
                    f'WATCHDOG TIMEOUT: No health_status for {elapsed:.1f}s → E_STOP'
                )
                self.current_safety_status = SafetyStatus.E_STOP
            
            self.safety_pub.publish(safety_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
