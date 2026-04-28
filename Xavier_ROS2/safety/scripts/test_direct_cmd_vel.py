#!/usr/bin/env python3
"""
Direct CMD_VEL Test Script
Bypass ALL layers - publish cmd_vel directly to test robot response
Use this to isolate if problem is in:
1. Robot's cmd_vel subscriber
2. Safety node logic
3. MQTT/Joystick pipeline
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time

class DirectCmdVelTester(Node):
    def __init__(self):
        super().__init__('direct_cmd_vel_tester')
        
        # Publisher directly to /cmd_vel
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Timer for publishing test commands
        self.timer = self.create_timer(0.1, self.publish_test_cmd)  # 10Hz
        
        # Test sequence
        self.test_index = 0
        self.test_duration = 0
        
        self.get_logger().info("=" * 60)
        self.get_logger().info("DIRECT CMD_VEL TESTER STARTED")
        self.get_logger().info("This will send cmd_vel commands directly to robot")
        self.get_logger().info("Watch robot response to identify the problem layer")
        self.get_logger().info("=" * 60)
        
    def publish_test_cmd(self):
        cmd = Twist()
        
        # Test sequence - each test runs for 3 seconds
        self.test_duration += 0.1
        
        if self.test_duration >= 3.0:
            self.test_index += 1
            self.test_duration = 0.0
            
        if self.test_index == 0:
            # Test 1: Stop (baseline)
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 1/6: STOP (baseline) - Robot should NOT move")
                
        elif self.test_index == 1:
            # Test 2: Pure steering RIGHT
            cmd.linear.x = 0.0
            cmd.angular.z = 0.5  # Positive = turn right
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 2/6: STEER RIGHT (ang_z=+0.5) - Robot should turn wheels RIGHT")
                
        elif self.test_index == 2:
            # Test 3: Pure steering LEFT
            cmd.linear.x = 0.0
            cmd.angular.z = -0.5  # Negative = turn left
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 3/6: STEER LEFT (ang_z=-0.5) - Robot should turn wheels LEFT")
                
        elif self.test_index == 3:
            # Test 4: Small forward movement
            cmd.linear.x = 0.5
            cmd.angular.z = 0.0
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 4/6: FORWARD SLOW (lin_x=0.5) - Robot should move FORWARD slowly")
                
        elif self.test_index == 4:
            # Test 5: Forward + Steering RIGHT
            cmd.linear.x = 0.5
            cmd.angular.z = 0.3
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 5/6: FORWARD + STEER RIGHT - Robot should move forward while turning")
                
        elif self.test_index == 5:
            # Test 6: Stop again
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if self.test_duration < 0.2:
                self.get_logger().info("🧪 TEST 6/6: STOP - Robot should STOP completely")
                
        else:
            # Restart sequence
            self.test_index = 0
            self.test_duration = 0.0
            self.get_logger().info("")
            self.get_logger().info("=" * 60)
            self.get_logger().info("🔄 RESTARTING TEST SEQUENCE")
            self.get_logger().info("=" * 60)
            return
        
        # Publish the command
        self.cmd_vel_pub.publish(cmd)
        
        # Throttled logging
        if int(self.test_duration * 10) % 10 == 0:  # Every 1 second
            self.get_logger().info(
                f"   📤 Publishing: lin_x={cmd.linear.x:.2f}, ang_z={cmd.angular.z:.2f} "
                f"(t={self.test_duration:.1f}s)"
            )


def main(args=None):
    rclpy.init(args=args)
    
    tester = DirectCmdVelTester()
    
    try:
        rclpy.spin(tester)
    except KeyboardInterrupt:
        tester.get_logger().info("\n🛑 Test stopped by user")
    finally:
        # Send stop command before exiting
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0
        stop_cmd.angular.z = 0.0
        tester.cmd_vel_pub.publish(stop_cmd)
        tester.get_logger().info("🛑 Sent STOP command before exit")
        
        tester.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
