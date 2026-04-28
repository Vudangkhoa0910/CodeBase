#!/usr/bin/env python3
"""
x_scout_node.py – ROS 2 Humble port - OPTIMIZED
X-Scout motor controller driver for Bulldog01

Optimized to match ROS1 behavior:
- Blocking serial read (not timer-based polling)
- Uses dedicated thread for serial reading like ROS1's while loop
- No CPU waste from polling
"""
import os, sys, time, logging, serial
import threading
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8
from cargobot_msgs.msg import BatteryStatus, RCIn

STATUS_ID   = 0x01
REMOTE_ID   = 0x02
COMMAND_ID  = 0x03

STATUS_SIZE  = 12
REMOTE_SIZE  = 27  # 12 channels
COMMAND_SIZE = 8   # Same as ROS1

BATTERY_VOLTAGE_MAX = 29.4   # V
BATTERY_VOLTAGE_MIN = 21.0   # V

WHEEL_2WD = 0x00
WHEEL_4WD = 0xFF

class XScout(Node):
    def __init__(self):
        super().__init__('x_scout')

        # Declare + read parameters
        self.declare_parameter('port', '/dev/ttySCOUT')
        self.declare_parameter('baudrate', 115200)
        self.port     = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value

        # Serial - NO TIMEOUT like ROS1 (blocking read)
        try:
            self.serial_scout = serial.Serial(port=self.port,
                                              baudrate=self.baudrate,
                                              timeout=None,  # Blocking read like ROS1
                                              write_timeout=0.1)
        except serial.SerialException as e:
            self.get_logger().fatal(f"Cannot open {self.port}: {e}")
            sys.exit(1)

        # ROS interfaces
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(UInt8, '/wheel_drive_mode', self.wheel_drive_mode_cb, 10)
        self.odom_pub     = self.create_publisher(Odometry, '/odom',  10)
        self.remote_pub   = self.create_publisher(RCIn,     '/rc/in', 10)
        self.battery_pub  = self.create_publisher(BatteryStatus, '/battery_status', 10)

        # NO TIMER - use dedicated thread for blocking serial read like ROS1
        self._running = True
        self._serial_thread = threading.Thread(target=self._serial_read_loop, daemon=True)
        self._serial_thread.start()

        # Internal state
        self.linear_vel_cmd = 0.0
        self.angular_vel_cmd = 0.0
        self.wheel_drive_mode = WHEEL_2WD  # Default to 2WD (same as ROS1)
        self.channels = []
        self.status_seq = 0
        self.pre_status_seq = 0
        self.remote_seq = 0
        self.pre_remote_seq = 0
        
        # State variables for feedback (same as ROS1)
        self.linear_vel_fb = 0
        self.steering_ang_fb = 0
        self.mode = 0
        self.voltage = 0
        self.current = 0

        # Logging setup - use /tmp for logs in ROS2
        logdir = '/tmp/x_scout_logs'
        os.makedirs(logdir, exist_ok=True)
        tstamp = time.strftime('%Y%m%d%H%M%S')
        logfile = os.path.join(logdir, f'x_scout_{tstamp}.log')
        logging.basicConfig(filename=logfile, level=logging.ERROR,
                            format='%(asctime)s - %(levelname)s - %(message)s')

    # ------------------------------------------------------------------

    def cmd_vel_cb(self, msg: Twist):
        self.linear_vel_cmd  = msg.linear.x
        self.angular_vel_cmd = msg.angular.z
        
        # Send command immediately like ROS1 (no throttling)
        try:
            self.send_command(self.linear_vel_cmd, self.angular_vel_cmd, self.wheel_drive_mode)
        except serial.SerialTimeoutException as e:
            self.get_logger().error(f"Serial timeout: {e}")
        except Exception as e:
            self.get_logger().error(f"Send command error: {e}")

    def wheel_drive_mode_cb(self, msg: UInt8):
        """Callback for wheel drive mode - same as ROS1"""
        self.wheel_drive_mode = msg.data if msg.data in [WHEEL_2WD, WHEEL_4WD] else WHEEL_2WD

    # ------------------------------------------------------------------

    def _serial_read_loop(self):
        """Dedicated thread for blocking serial read - matches ROS1's while loop exactly.
        
        This is much more CPU efficient than timer-based polling because:
        - Blocks on serial.read() until data arrives (no busy waiting)
        - Only wakes up when actual data is available
        - Uses zero CPU when idle (same as ROS1)
        """
        while self._running and rclpy.ok():
            try:
                self._receive_data()
            except serial.SerialException as e:
                self.get_logger().error(f"Serial error: {e}")
                time.sleep(0.1)  # Brief pause on error
            except Exception as e:
                self.get_logger().error(f"Unexpected error in serial loop: {e}")
                time.sleep(0.01)  # Brief pause
    
    def _receive_data(self):
        """Read and process serial data - exact port of ROS1 recieveData() function.
        Uses blocking read (no timeout) so it waits for data instead of polling.
        """
        # Blocking read for header byte (like ROS1 readable() + read())
        header = self.serial_scout.read(1)
        if not header or header[0] != 0xff:
            return  # Skip until start byte

        pkt_id = self.serial_scout.read(1)
        if not pkt_id:
            return

        if pkt_id[0] == STATUS_ID:
            data = self.serial_scout.read(STATUS_SIZE - 2)
            if len(data) != STATUS_SIZE - 2:
                return
            # Checksum calculation same as ROS1
            checksum = (sum(data[:STATUS_SIZE - 3]) + 0xff + STATUS_ID) & 0xff
            if checksum == data[STATUS_SIZE - 3]:
                self.status_seq += 1
                self.linear_vel_fb = int.from_bytes(data[0:2], 'big', signed=True)
                self.steering_ang_fb = int.from_bytes(data[2:4], 'big', signed=True)
                self.mode = data[4]
                self.voltage = int.from_bytes(data[5:7], 'big')
                self.current = int.from_bytes(data[7:9], 'big', signed=True)
                
                # Log at DEBUG level instead of print() to avoid stdout I/O overhead
                # print() at serial rate (~50Hz) wastes significant CPU on ARM64
                self.get_logger().debug(
                    f'linear:{self.linear_vel_fb} angular:{self.steering_ang_fb} '
                    f'mode:{self.mode} voltage:{self.voltage} current:{self.current}')
                
                # Only publish when seq changed (same as ROS1)
                if self.pre_status_seq != self.status_seq:
                    self.pre_status_seq = self.status_seq
                    
                    # Publish odom
                    odom = Odometry()
                    odom.header.stamp = self.get_clock().now().to_msg()
                    odom.header.frame_id = 'base'
                    odom.twist.twist.linear.x = self.linear_vel_fb / 1000.0
                    odom.twist.twist.angular.z = self.steering_ang_fb / 1000.0
                    self.odom_pub.publish(odom)

                    # Publish battery (same as ROS1)
                    batt = BatteryStatus()
                    if self.voltage > BATTERY_VOLTAGE_MAX * 10:
                        battery_voltage = int(BATTERY_VOLTAGE_MAX * 10)
                    elif self.voltage < BATTERY_VOLTAGE_MIN * 10:
                        battery_voltage = int(BATTERY_VOLTAGE_MIN * 10)
                    else:
                        battery_voltage = self.voltage
                    batt.battery_voltage = self.voltage
                    batt.battery_percent = int(
                        (battery_voltage - BATTERY_VOLTAGE_MIN * 10.0) /
                        (BATTERY_VOLTAGE_MAX - BATTERY_VOLTAGE_MIN) * 10.0)
                    self.battery_pub.publish(batt)

        elif pkt_id[0] == REMOTE_ID:
            data = self.serial_scout.read(REMOTE_SIZE - 2)
            if len(data) != REMOTE_SIZE - 2:
                return
            # Checksum calculation same as ROS1
            checksum = (sum(data[:REMOTE_SIZE - 3]) + 0xff + REMOTE_ID) & 0xff
            if checksum == data[REMOTE_SIZE - 3]:
                self.remote_seq += 1
                channels = []
                for i in range((REMOTE_SIZE - 3) // 2):
                    value = int.from_bytes(data[2*i:2*i+2], 'big')
                    channels.append(value)
                self.channels = channels
                
                # Only publish when seq changed (same as ROS1)
                if self.pre_remote_seq != self.remote_seq:
                    self.pre_remote_seq = self.remote_seq
                    rc = RCIn()
                    rc.header.stamp = self.get_clock().now().to_msg()
                    rc.header.frame_id = 'base'
                    rc.channels = self.channels
                    self.remote_pub.publish(rc)

    # ------------------------------------------------------------------

    def send_command(self, lin, ang, wheel_drive_mode):
        cmd = bytearray()
        cmd += b'\xff'
        cmd += bytes([COMMAND_ID])
        cmd += int(lin * 1000).to_bytes(2, 'big', signed=True)
        cmd += int(ang * 1000).to_bytes(2, 'big', signed=True)
        cmd += bytes([wheel_drive_mode])  # Add wheel drive mode byte (same as ROS1)
        cmd.append(sum(cmd) & 0xff)
        
        # Check if serial is writable before sending (same as ROS1)
        if self.serial_scout.writable():
            self.serial_scout.write(cmd)
        else:
            self.get_logger().warn(f"Serial not writable, cmd dropped: lin={lin:.3f}, ang={ang:.3f}")
    
    def stop(self):
        """Stop the serial read thread and close serial port."""
        self._running = False
        try:
            self.serial_scout.close()  # This will unblock the blocking read
        except Exception:
            pass

# ----------------------------------------------------------------------

def main():
    rclpy.init()
    node = XScout()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()  # Stop serial thread
        node.destroy_node()
        rclpy.shutdown()
