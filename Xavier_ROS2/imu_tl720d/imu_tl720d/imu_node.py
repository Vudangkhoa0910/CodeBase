import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, Vector3
from scipy.spatial.transform import Rotation as R
import struct
import can
import math
import time
import threading

class IMUHandler:
    def __init__(self, logger, clock):
        self.logger = logger
        self.clock = clock
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.acc_x = 0.0
        self.acc_y = 0.0
        self.acc_z = 0.0
        self.gyro_x = 0.0
        self.gyro_y = 0.0
        self.gyro_z = 0.0
        self.last_frame_time = time.time()
        self.frame_count = 0
        # Track which frame types have been received (angle=0x00, acc=0x01, gyro=0x02)
        self._recv_angle = False
        self._recv_acc   = False
        self._recv_gyro  = False

    def parse_frame(self, data):
        if len(data) != 8:
            return False
        flag = data[7]
        if flag == 0x00:  # Angle frame
            # self.logger.info("Angle frame")
            self.roll = struct.unpack('<h', data[0:2])[0] / 100.0
            self.pitch = struct.unpack('<h', data[2:4])[0] / 100.0
            self.yaw = struct.unpack('<h', data[4:6])[0] / 100.0
            self.frame_count += 1
            self._recv_angle = True
            return True
        elif flag == 0x01:  # Acceleration frame
            # self.logger.info(" Acceleration frame")
            self.acc_x = struct.unpack('<h', data[0:2])[0] / 1000.0
            self.acc_y = struct.unpack('<h', data[2:4])[0] / 1000.0
            self.acc_z = struct.unpack('<h', data[4:6])[0] / 1000.0
            self.frame_count += 1
            self._recv_acc = True
            return True
        elif flag == 0x02:  # Gyro frame
            # self.logger.info(" Gyro frame")
            self.gyro_x = struct.unpack('<h', data[0:2])[0] / 100.0 * math.pi / 180.0
            self.gyro_y = struct.unpack('<h', data[2:4])[0] / 100.0 * math.pi / 180.0
            self.gyro_z = struct.unpack('<h', data[4:6])[0] / 100.0 * math.pi / 180.0
            self.frame_count += 1
            self._recv_gyro = True
            return True
        return False

    def is_ready(self):
        # Publish khi đã nhận đủ cả 3 loại frame (angle + acc + gyro)
        # Safety timeout 50ms (= 5x chu kỳ 10ms): publish kể cả khi thiếu frame để tránh block
        all_types = self._recv_angle and self._recv_acc and self._recv_gyro
        timeout = (time.time() - self.last_frame_time) > 0.05  # 50ms safety timeout
        if all_types or timeout:
            self.last_frame_time = time.time()
            return True
        return False

    def reset(self):
        self.frame_count = 0
        self._recv_angle = False
        self._recv_acc   = False
        self._recv_gyro  = False

    def get_imu_msg(self):
        imu = Imu()
        imu.header.stamp = self.clock.now().to_msg()
        imu.header.frame_id = "imu_link"

        # Orientation: Quaternion from Euler ZYX (Yaw, Pitch, Roll)
        r = R.from_euler('zyx', [self.yaw, self.pitch, self.roll], degrees=True)
        q = r.as_quat()  # [x, y, z, w]
        imu.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])

        # Angular velocity: Gyro in rad/s
        imu.angular_velocity = Vector3(x=self.gyro_x, y=self.gyro_y, z=self.gyro_z)

        # Linear acceleration: Acc in m/s² (g * 9.81)
        imu.linear_acceleration = Vector3(x=self.acc_x * 9.81, y=self.acc_y * 9.81, z=self.acc_z * 9.81)

        # Covariance — realistic values for TL720D
        # Orientation: ~0.5 deg RMS → variance = (0.5 * pi/180)^2 ≈ 7.6e-5 rad²
        # Angular velocity: ~0.01 deg/s RMS → (0.01 * pi/180)^2 ≈ 3.0e-8 (rad/s)²
        # Linear acceleration: ~0.001g RMS → (0.001 * 9.81)^2 ≈ 9.6e-5 (m/s²)²
        orient_var = 7.6e-5
        gyro_var = 3.0e-8
        accel_var = 9.6e-5
        imu.orientation_covariance = [
            orient_var, 0.0, 0.0,
            0.0, orient_var, 0.0,
            0.0, 0.0, orient_var
        ]
        imu.angular_velocity_covariance = [
            gyro_var, 0.0, 0.0,
            0.0, gyro_var, 0.0,
            0.0, 0.0, gyro_var
        ]
        imu.linear_acceleration_covariance = [
            accel_var, 0.0, 0.0,
            0.0, accel_var, 0.0,
            0.0, 0.0, accel_var
        ]

        return imu

class ImuNode(Node):
    """IMU TL720D Node - OPTIMIZED with blocking CAN read.
    
    Uses dedicated thread for blocking CAN bus read instead of timer polling.
    This is more CPU efficient as it only wakes up when data arrives.
    """
    
    def __init__(self):
        super().__init__('imu_tl720d_node')
        
        self.publisher = self.create_publisher(Imu, '/imu/data', 10)

        # CAN bus setup (SocketCAN can0, baudrate 1Mbps)
        self.bus = can.interface.Bus(channel='can0', interface='socketcan', receive_own_messages=False)

        self.handler = IMUHandler(self.get_logger(), self.get_clock())
        
        # Use dedicated thread for blocking CAN read instead of timer polling
        self._running = True
        self._can_thread = threading.Thread(target=self._can_read_loop, daemon=True)
        self._can_thread.start()

        self.get_logger().info('IMU TL720D Node started - Listening on can0 at 1Mbps, publishing /imu/data')

    def _can_read_loop(self):
        """Dedicated thread for blocking CAN read.
        
        This is more CPU efficient than timer-based polling because:
        - Blocks on CAN bus recv() until data arrives
        - No busy waiting or polling overhead
        """
        while self._running and rclpy.ok():
            try:
                # Blocking read with timeout (to allow clean shutdown)
                msg = self.bus.recv(timeout=0.1)  # 100ms timeout for shutdown check
                if msg is None:
                    continue
                    
                if msg.arbitration_id == 0x585:
                    self.handler.parse_frame(msg.data)
                    
                    # Publish when ready (3 frames received)
                    if self.handler.is_ready():
                        imu_msg = self.handler.get_imu_msg()
                        try:
                            self.publisher.publish(imu_msg)
                            self.handler.reset()
                        except Exception:
                            pass  # Context shutdown
            except can.CanError as e:
                self.get_logger().error(f"CAN error: {e}")
                time.sleep(0.1)
            except Exception as e:
                self.get_logger().error(f"Unexpected error in CAN loop: {e}")
                time.sleep(0.01)
    
    def stop(self):
        """Stop the CAN read thread."""
        self._running = False
        try:
            self.bus.shutdown()
        except Exception:
            pass

    def destroy_node(self):
        self.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            node.stop()
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()