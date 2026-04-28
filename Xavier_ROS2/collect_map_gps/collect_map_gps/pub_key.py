#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class KeyboardPublisher(Node):
    def __init__(self):
        super().__init__('keyboard_publisher')
        # Initialize ROS2 Publisher
        self.pub = self.create_publisher(String, 'keyboard_input', 1)
        # Initialize Timer to read input from keyboard (0.1s equivalent to ROS1 Duration)
        self.timer = self.create_timer(0.1, self.keyboard_input_callback)
        self.get_logger().info("Keyboard Publisher Node started.")

    def publish_value(self, value):
        msg = String()
        msg.data = str(value)
        self.pub.publish(msg)

    def keyboard_input_callback(self):
        # Read keyboard input - Logic remains the same as ROS1
        user_input = input("Enter a value: ")
        # Publish the value
        self.publish_value(user_input)

def main(args=None):
    try:
        rclpy.init(args=args)
        node = KeyboardPublisher()
        # Spin node
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("ROS node interrupted.")
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
