#!/usr/bin/env python3
"""
Interactive AI Angular Offset Tuner
Publishes Float32 to /robot_offset topic.

Usage (inside Docker):
    python3 /bulldog01_ros2_ws/tune_offset.py

Commands:
    <number>   Set offset directly (e.g. 0.005, -0.01)
    +<number>  Increment (e.g. +0.002)
    -<number>  Decrement (e.g. -0.001)
    q          Quit

Positive offset = steer LEFT, Negative = steer RIGHT
Current default: 0.002
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

class OffsetTuner(Node):
    def __init__(self):
        super().__init__('offset_tuner')
        self.pub = self.create_publisher(Float32, '/robot_offset', 10)
        self.offset = 0.002  # current default

    def publish_offset(self, val):
        self.offset = val
        msg = Float32()
        msg.data = float(val)
        self.pub.publish(msg)
        # Publish a few times to ensure delivery
        for _ in range(3):
            self.pub.publish(msg)

def main():
    rclpy.init()
    node = OffsetTuner()

    print("=" * 50)
    print("  AI Angular Offset Tuner")
    print("  + = steer LEFT,  - = steer RIGHT")
    print(f"  Current: {node.offset}")
    print("=" * 50)
    print("Commands: <number> | +N | -N | q")
    print()

    try:
        while True:
            try:
                cmd = input(f"offset [{node.offset:.4f}] > ").strip()
            except EOFError:
                break

            if not cmd:
                continue
            if cmd.lower() == 'q':
                break

            try:
                if cmd.startswith('+') or (cmd.startswith('-') and node.offset != 0):
                    # Check if it's increment/decrement or negative number
                    if cmd.startswith('+'):
                        val = node.offset + float(cmd[1:])
                    else:
                        # Could be negative number or decrement
                        # If starts with -- treat as decrement
                        val = float(cmd)  # try as absolute value first
                else:
                    val = float(cmd)

                node.publish_offset(val)
                print(f"  -> Published offset = {val:.6f}")
            except ValueError:
                print(f"  Invalid input: {cmd}")

    except KeyboardInterrupt:
        print()

    node.destroy_node()
    rclpy.shutdown()
    print("Done.")

if __name__ == '__main__':
    main()
