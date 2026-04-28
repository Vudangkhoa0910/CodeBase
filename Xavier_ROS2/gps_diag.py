#!/usr/bin/env python3
"""Quick GPS diagnostic: compare raw vs EKF filtered GPS."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
import time

class GPSDiag(Node):
    def __init__(self):
        super().__init__("gps_diag")
        self.rl = self.rn = 0.0
        self.fl = self.fn = 0.0
        self.rs = self.rc = self.fc = 0.0
        self.ox = self.oy = 0.0
        self.n = 0
        self.create_subscription(NavSatFix, "/ublox/fix", self.rcb, 10)
        self.create_subscription(NavSatFix, "/ekf/gps/filtered", self.fcb, 10)
        self.create_subscription(Odometry, "/ekf/odometry/filtered", self.ocb, 10)
        self.create_timer(1.0, self.print_status)

    def rcb(self, m):
        self.rl = m.latitude
        self.rn = m.longitude
        self.rs = m.status.status
        self.rc = m.position_covariance[0]

    def fcb(self, m):
        self.fl = m.latitude
        self.fn = m.longitude
        self.fc = m.position_covariance[0]

    def ocb(self, m):
        self.ox = m.pose.pose.position.x
        self.oy = m.pose.pose.position.y

    def print_status(self):
        if not self.rl:
            return
        dl = (self.fl - self.rl) * 111111
        dn = (self.fn - self.rn) * 111111 * 0.9336
        d = (dl**2 + dn**2)**0.5
        print(
            f"RAW: {self.rl:.7f},{self.rn:.7f} (s={self.rs} c={self.rc:.3f}) | "
            f"EKF: {self.fl:.7f},{self.fn:.7f} (Pc={self.fc:.4f}) | "
            f"odom: x={self.ox:.1f} y={self.oy:.1f} | DRIFT={d:.1f}m",
            flush=True,
        )
        self.n += 1
        if self.n >= 10:
            raise SystemExit

def main():
    rclpy.init()
    rclpy.spin(GPSDiag())

if __name__ == "__main__":
    main()
