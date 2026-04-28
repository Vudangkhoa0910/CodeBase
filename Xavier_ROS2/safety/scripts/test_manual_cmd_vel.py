#!/usr/bin/env python3
"""
Manual CMD_VEL Publisher - Interactive Mode
Allows you to send custom cmd_vel values manually
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import termios
import tty

class ManualCmdVelPublisher(Node):
    def __init__(self):
        super().__init__('manual_cmd_vel_publisher')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.linear_x = 0.0
        self.angular_z = 0.0
        
        self.get_logger().info("=" * 60)
        self.get_logger().info("MANUAL CMD_VEL PUBLISHER")
        self.get_logger().info("=" * 60)
        self.get_logger().info("")
        self.get_logger().info("Keyboard Controls:")
        self.get_logger().info("  w/s : Increase/Decrease linear velocity (forward/backward)")
        self.get_logger().info("  a/d : Increase/Decrease angular velocity (left/right)")
        self.get_logger().info("  SPACE : STOP (zero all velocities)")
        self.get_logger().info("  q : Quit")
        self.get_logger().info("")
        self.get_logger().info("Step size: 0.1 for both linear and angular")
        self.get_logger().info("=" * 60)
        
        # Create timer to publish at 10Hz
        self.timer = self.create_timer(0.1, self.publish_cmd)
        
    def publish_cmd(self):
        cmd = Twist()
        cmd.linear.x = self.linear_x
        cmd.angular.z = self.angular_z
        self.cmd_vel_pub.publish(cmd)
        
    def update_velocity(self, linear_delta, angular_delta):
        self.linear_x += linear_delta
        self.angular_z += angular_delta
        
        # Clamp values
        self.linear_x = max(-2.0, min(2.0, self.linear_x))
        self.angular_z = max(-1.0, min(1.0, self.angular_z))
        
        self.get_logger().info(
            f"📤 CMD: lin_x={self.linear_x:.2f}, ang_z={self.angular_z:.2f}"
        )
    
    def stop(self):
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.get_logger().info("🛑 STOP - All velocities set to ZERO")


def get_key():
    """Get single keypress from terminal"""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(sys.stdin.fileno())
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch


def main(args=None):
    rclpy.init(args=args)
    publisher = ManualCmdVelPublisher()
    
    # Start spinning in background thread
    import threading
    spin_thread = threading.Thread(target=rclpy.spin, args=(publisher,), daemon=True)
    spin_thread.start()
    
    try:
        while rclpy.ok():
            key = get_key()
            
            if key == 'w':
                publisher.update_velocity(0.1, 0.0)
            elif key == 's':
                publisher.update_velocity(-0.1, 0.0)
            elif key == 'a':
                publisher.update_velocity(0.0, 0.1)
            elif key == 'd':
                publisher.update_velocity(0.0, -0.1)
            elif key == ' ':
                publisher.stop()
            elif key == 'q':
                publisher.get_logger().info("Quitting...")
                break
            elif key == '\x03':  # Ctrl+C
                break
                
    except KeyboardInterrupt:
        pass
    finally:
        # Send stop command
        publisher.stop()
        publisher.publish_cmd()
        
        publisher.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
