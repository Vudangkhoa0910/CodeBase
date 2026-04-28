#!/usr/bin/env python3
"""
Sonar Serial Reader Node for Bulldog01

Reads sonar data from SENSOR_HUB serial port using custom protocol:
- Header: 0xFF
- ID: Sonar ID (0x00-0x11)
- Data: 2 bytes (high + low) = distance in mm
- Checksum: (byte0 + byte1 + byte2 + byte3) & 0xFF

This node publishes sonar data as sensor_msgs/Range messages.

Based on bulldog01 ROS1 implementation in ldlidar_stl_ros package.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
import serial
import threading
import struct


class SonarSerialReader(Node):
    """ROS2 node to read sonar data from serial port."""
    
    # Sonar protocol constants
    HEADER = 0xFF
    VALID_IDS = [0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x10, 0x11]
    
    def __init__(self):
        super().__init__('sonar_serial_reader')
        
        # Declare parameters
        self.declare_parameter('port', '/dev/ttySENSOR_HUB')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('sensor_count', 4)
        
        # Sonar configuration parameters (matching bulldog01 ROS1 config)
        # Default: 4 sonars - back, left, right, front_down
        self.declare_parameter('sonar.id_0.name', 'back')
        self.declare_parameter('sonar.id_0.min_range', 0.28)
        self.declare_parameter('sonar.id_0.max_range', 4.5)
        self.declare_parameter('sonar.id_0.field_of_view', 0.67)
        
        self.declare_parameter('sonar.id_1.name', 'left')
        self.declare_parameter('sonar.id_1.min_range', 0.03)
        self.declare_parameter('sonar.id_1.max_range', 4.5)
        self.declare_parameter('sonar.id_1.field_of_view', 1.04)
        
        self.declare_parameter('sonar.id_2.name', 'right')
        self.declare_parameter('sonar.id_2.min_range', 0.03)
        self.declare_parameter('sonar.id_2.max_range', 4.5)
        self.declare_parameter('sonar.id_2.field_of_view', 1.04)
        
        self.declare_parameter('sonar.id_3.name', 'front_down')
        self.declare_parameter('sonar.id_3.min_range', 0.03)
        self.declare_parameter('sonar.id_3.max_range', 4.5)
        self.declare_parameter('sonar.id_3.field_of_view', 1.04)
        
        # Get parameters
        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.sensor_count = self.get_parameter('sensor_count').get_parameter_value().integer_value
        
        # Load sonar configurations
        self.sonar_configs = {}
        self.publishers = {}
        self.distances = {}
        
        for i in range(self.sensor_count):
            name = self.get_parameter(f'sonar.id_{i}.name').get_parameter_value().string_value
            min_range = self.get_parameter(f'sonar.id_{i}.min_range').get_parameter_value().double_value
            max_range = self.get_parameter(f'sonar.id_{i}.max_range').get_parameter_value().double_value
            fov = self.get_parameter(f'sonar.id_{i}.field_of_view').get_parameter_value().double_value
            
            self.sonar_configs[i] = {
                'name': name,
                'min_range': min_range,
                'max_range': max_range,
                'field_of_view': fov
            }
            
            # Create publisher for each sonar
            topic_name = f'/sonar/{name}'
            self.publishers[i] = self.create_publisher(Range, topic_name, 10)
            self.distances[i] = 0.0
            
            self.get_logger().info(f'Sonar {i}: {name} -> {topic_name}')
        
        # Serial port
        self.serial_port = None
        self.running = False
        self.read_thread = None
        
        # Parser state
        self.state = 'HEAD'
        self.buffer = []
        
        # Initialize serial connection
        self.init_serial()
        
        # Start reading thread
        self.start_reading()
        
        # Timer to publish sonar data at 20Hz
        self.timer = self.create_timer(0.05, self.publish_sonar_data)
        
        self.get_logger().info(f'Sonar Serial Reader initialized on {self.port} @ {self.baudrate}')
    
    def init_serial(self):
        """Initialize serial port connection."""
        try:
            self.serial_port = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=0.1
            )
            self.get_logger().info(f'Serial port {self.port} opened successfully')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port {self.port}: {e}')
            self.serial_port = None
    
    def start_reading(self):
        """Start the serial reading thread."""
        if self.serial_port is None:
            return
        
        self.running = True
        self.read_thread = threading.Thread(target=self.read_serial_loop, daemon=True)
        self.read_thread.start()
    
    def read_serial_loop(self):
        """Main loop to read and parse serial data."""
        while self.running and self.serial_port is not None:
            try:
                if self.serial_port.in_waiting > 0:
                    data = self.serial_port.read(self.serial_port.in_waiting)
                    for byte in data:
                        self.parse_byte(byte)
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break
    
    def parse_byte(self, byte):
        """
        Parse a single byte using the sonar protocol state machine.
        
        Protocol: 0xFF | ID | DATA_HIGH | DATA_LOW | CHECKSUM
        """
        if self.state == 'HEAD':
            if byte == self.HEADER:
                self.buffer = [byte]
                self.state = 'ID'
        
        elif self.state == 'ID':
            if byte in self.VALID_IDS[:self.sensor_count]:
                self.buffer.append(byte)
                self.state = 'DATA_HIGH'
            else:
                # Invalid ID, reset
                self.state = 'HEAD'
                self.buffer = []
        
        elif self.state == 'DATA_HIGH':
            self.buffer.append(byte)
            self.state = 'DATA_LOW'
        
        elif self.state == 'DATA_LOW':
            self.buffer.append(byte)
            self.state = 'CHECKSUM'
        
        elif self.state == 'CHECKSUM':
            self.buffer.append(byte)
            
            # Verify checksum
            calculated_checksum = (self.buffer[0] + self.buffer[1] + self.buffer[2] + self.buffer[3]) & 0xFF
            
            if calculated_checksum == byte:
                # Valid packet
                sonar_id = self.buffer[1]
                distance_mm = (self.buffer[2] << 8) + self.buffer[3]
                distance_m = distance_mm / 1000.0
                
                if sonar_id < self.sensor_count:
                    # Apply min/max range limits
                    config = self.sonar_configs[sonar_id]
                    if distance_m <= config['min_range'] and distance_m > 0:
                        distance_m = config['min_range']
                    elif distance_m >= config['max_range'] or distance_m == 0:
                        distance_m = config['max_range']
                    
                    self.distances[sonar_id] = distance_m
            
            # Reset state
            self.state = 'HEAD'
            self.buffer = []
    
    def publish_sonar_data(self):
        """Publish sonar data as Range messages."""
        for sonar_id, distance in self.distances.items():
            if sonar_id not in self.sonar_configs:
                continue
            
            config = self.sonar_configs[sonar_id]
            
            msg = Range()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = f"sonar_{config['name']}_link"
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = config['field_of_view']
            msg.min_range = config['min_range']
            msg.max_range = config['max_range']
            msg.range = distance
            
            self.publishers[sonar_id].publish(msg)
    
    def destroy_node(self):
        """Clean up resources."""
        self.running = False
        if self.read_thread is not None:
            self.read_thread.join(timeout=1.0)
        if self.serial_port is not None:
            self.serial_port.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SonarSerialReader()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
