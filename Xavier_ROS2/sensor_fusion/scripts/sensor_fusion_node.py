#!/usr/bin/env python3
"""
sensor_fusion_node.py – ROS 2 Humble port
Extended Kalman Filter for sensor fusion (GPS + IMU + Odometry)
Ported from ROS1: bulldog01/catkin_ws/src/dev/sensor_fusion/scripts/sensor_fusion_node.py
"""

import rclpy
from rclpy.node import Node
import utm
from sensor_msgs.msg import Imu, NavSatFix
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
import numpy as np
import math
from scipy.linalg import inv

# Import tf_transformations for quaternion/euler conversions
try:
    from tf_transformations import euler_from_quaternion, quaternion_from_euler
except ImportError:
    # Fallback implementation if tf_transformations not available
    def euler_from_quaternion(q):
        """Convert quaternion [x, y, z, w] to euler [roll, pitch, yaw]"""
        x, y, z, w = q
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def quaternion_from_euler(roll, pitch, yaw):
        """Convert euler [roll, pitch, yaw] to quaternion [x, y, z, w]"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        w = cr * cp * cy + sr * sp * sy
        
        return [x, y, z, w]


# Distance from GPS antenna to robot origin (meters)
distance_gps2ori = 0.0

# Covariance matrices for EKF
Q = np.diag([
    1.0,
    np.deg2rad(1.0)  # variance of yaw_rate
])**2  # predict state covariance

R = np.diag([1000, 1000, 0.1])**2  # Observation x, y position covariance

acc_offset = -0.03


class EKF:
    """Extended Kalman Filter for robot pose estimation"""
    
    def __init__(self, Q, R, rate=50.0):
        self.Q = Q
        self.R = R
        self.dt = 1.0 / rate
    
    def __motion_model(self, x, u):
        """
        Motion model
        x_{t+1} = x_t + v*dt*cos(yaw)
        y_{t+1} = y_t + v*dt*sin(yaw)
        yaw_{t+1} = yaw_{t} + w*dt
        v_{t+1} = v{t} + a*dt 

        x = [x, y, yaw, v]
        u = [a, w]
        """
        F = np.array([[1.0, 0, 0, math.cos(x[2, 0]) * self.dt],
                      [0, 1.0, 0, math.sin(x[2, 0]) * self.dt], 
                      [0, 0, 1.0, 0],
                      [0, 0, 0.0, 1.0]])

        B = np.array([[0.0, 0.0],
                      [0.0, 0.0],
                      [0.0, self.dt],
                      [self.dt, 0.0]])

        x = np.dot(F, x) + np.dot(B, u)
        return x

    def __jacob_f_b(self, x, u):
        """
        Jacobian of Motion Model
        """
        yaw = x[2, 0]
        v = x[3, 0]
        jF = np.array([[1.0, 0.0, -self.dt * math.sin(yaw) * v, self.dt * math.cos(yaw)],
                       [0.0, 1.0, self.dt * math.cos(yaw) * v, self.dt * math.sin(yaw)],
                       [0.0, 0.0, 1.0, 0.0],
                       [0.0, 0.0, 0.0, 1.0]])
        jB = np.array([[0, 0],
                       [0, 0],
                       [0, self.dt],
                       [self.dt, 0]])
        return jF, jB

    def __jacob_h(self):
        """Jacobian of Observation Model"""
        jH = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1]])
        return jH

    def __observation_model(self, x):
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1]
        ])
        z = np.dot(H, x)
        return z 

    def __ekf_estimation(self, xEst, PEst, z, u):
        # Predict
        xPred = self.__motion_model(xEst, u)
        jF, jB = self.__jacob_f_b(xEst, u)
        PPred = np.dot(jF, np.dot(PEst, jF.T)) + np.dot(jB, np.dot(self.Q, jB.T))

        # Update
        jH = self.__jacob_h()
        zPred = self.__observation_model(xPred) 
        y = z - zPred
        S = np.dot(jH, np.dot(PPred, jH.T)) + self.R
        K = np.dot(PPred, np.dot(jH.T, inv(S)))
        xEst = xPred + np.dot(K, y)
        PEst = np.dot((np.eye(len(xEst)) - np.dot(K, jH)), PPred)
        return xEst, PEst

    def estimate(self, xEst, PEst, z, u, R):
        self.R = R
        return self.__ekf_estimation(xEst, PEst, z, u)


class SensorFusion(Node):
    """
    Sensor Fusion Node using Extended Kalman Filter
    Fuses GPS, IMU, and Odometry data
    """
    
    def __init__(self):
        super().__init__('ekf_node')
        
        # State variables
        self.x_utm = 0.0
        self.y_utm = 0.0
        self.roll_imu = 0.0
        self.pitch_imu = 0.0
        self.yaw_imu = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.acc_imu = 0.0
        self.w_imu = 0.0
        self.sub_imu = False
        
        self.v_odom = 0.0
        self.sub_odom = False

        self.long_origin = None
        self.lat_origin = None
        self.lat = 0.0
        self.long = 0.0
        self.sub_gps = False

        self.easting_ori = None
        self.northing_ori = None
        self.zone_number_ori = None
        self.zone_letter_ori = None

        self.easting_ori2odom_ori = 0
        self.northing_ori2odom_ori = 0

        self.flag_start = False

        self.x_fusion = 0.0
        self.y_fusion = 0.0

        # Subscribers
        self.gps_sub = self.create_subscription(
            NavSatFix, '/ublox/fix', self.gps_callback, 10)
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # Publishers
        self.pub = self.create_publisher(Odometry, "ekf/odometry/filtered", 10)
        self.pub_gps_origin_ = self.create_publisher(NavSatFix, "ekf/gps/origin", 10)
        self.pub_utm_origin_ = self.create_publisher(Point, "ekf/utm/origin", 10)
        self.pub_gps = self.create_publisher(NavSatFix, "ekf/gps/filtered", 10)
        self.pub_imu = self.create_publisher(Imu, "ekf/imu/filtered", 10)

        # Timer for main loop
        self.rate_ = 50
        self.timer = self.create_timer(1.0 / self.rate_, self.timer_callback)
        self.origin_timer = self.create_timer(1.0, self.publish_origin)
        
        # EKF state
        self.xEst = np.zeros((4, 1))
        self.PEst = np.eye(4)
        self.ekf = None
        self.initialized = False
        self.R = np.diag([1000, 1000, 0.1])**2

        self.get_logger().info("Sensor Fusion EKF Node initialized")

    def imu_callback(self, msg):
        self.sub_imu = True
        orientation_q = msg.orientation
        list_q = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        self.roll, self.pitch, self.yaw_imu = euler_from_quaternion(list_q)
        self.w_imu = msg.angular_velocity.z
        self.acc_imu = msg.linear_acceleration.x 

    def odom_callback(self, msg):
        self.sub_odom = True
        self.v_odom = msg.twist.twist.linear.x 
    
    def longlat2xy(self, long, lat):
        """Convert longitude latitude to local XY coordinates"""
        easting, northing, _, _ = utm.from_latlon(lat, long)
        x = easting - self.easting_ori + self.easting_ori2odom_ori
        y = northing - self.northing_ori + self.northing_ori2odom_ori
        return x, y
    
    def xy2longlat(self, x, y):
        """Convert local XY coordinates to longitude latitude"""
        return utm.to_latlon(
            x + self.easting_ori - self.easting_ori2odom_ori, 
            y + self.northing_ori - self.northing_ori2odom_ori, 
            self.zone_number_ori, 
            self.zone_letter_ori
        )

    def gps_callback(self, msg):
        self.sub_gps = True
        long = msg.longitude
        lat = msg.latitude
        cov = msg.position_covariance[0]
        
        # ── Origin initialization ────────────────────────────────────────
        # Accept origin from: RTK (status=4), high-precision (cov<0.3),
        # OR regular GPS fix (cov<2.0, status>=0) — so origin is set even
        # without RTK base station. ROS1 only checked cov<0.3 and status==4,
        # which fails at locations without RTK → origin never set → EKF drift.
        _can_init = (
            msg.status.status == 4 or           # RTK Fixed
            cov < 0.3 or                        # High precision
            (msg.status.status >= 0 and cov < 2.0)  # Regular valid fix
        )
        if _can_init:
            if self.long_origin is None or self.lat_origin is None:
                self.long_origin = long
                self.lat_origin = lat
                self.easting_ori2odom_ori = self.x_fusion
                self.northing_ori2odom_ori = self.y_fusion
                self.get_logger().info(
                    f'GPS origin set: lat={lat:.6f} lon={long:.6f} '
                    f'cov={cov:.3f} status={msg.status.status}')
            if self.easting_ori is None or self.northing_ori is None:
                self.easting_ori, self.northing_ori, self.zone_number_ori, self.zone_letter_ori = \
                    utm.from_latlon(self.lat_origin, self.long_origin)
        
        # ── Measurement covariance R ─────────────────────────────────────
        # BUG FIX: Trước đây chỉ trust GPS khi RTK (status=4).
        # Khi không có RTK → R=1000² → EKF bỏ qua GPS hoàn toàn
        # → pure dead-reckoning → trôi 5–13m → routed_map sai → rẽ sớm!
        #
        # Fix: Dùng actual GPS covariance cho mọi fix hợp lệ.
        # GPS module đã tự báo cáo accuracy (cov ~0.01 RTK, ~0.6 normal).
        # Floor ở 1.0 để tránh over-trust GPS noise khi không có RTK.
        if msg.status.status == 4:  # RTK Fixed — highest trust
            self.R[0, 0] = cov
            self.R[1, 1] = cov
        elif msg.status.status >= 0 and cov > 0:  # Regular/SBAS fix
            # Trust GPS at self-reported accuracy, floor at 1.0m²
            # Trước: R=1000 → GPS bị ignore. Sau: R=max(cov,1.0) → GPS có trọng số
            self.R[0, 0] = max(cov, 1.0)
            self.R[1, 1] = self.R[0, 0]
        else:  # No fix (-1) or invalid
            self.R[0, 0] = 1000
            self.R[1, 1] = self.R[0, 0]

        # Convert GPS to local coordinates
        if self.easting_ori is not None and self.northing_ori is not None:
            self.x_utm, self.y_utm = self.longlat2xy(long, lat)
            self.x_utm = self.x_utm + distance_gps2ori * math.cos(self.yaw_imu)
            self.y_utm = self.y_utm + distance_gps2ori * math.sin(self.yaw_imu)
    
    def observation(self):
        """Get observation vector and control input"""
        z = np.array([[self.x_utm], [self.y_utm], [self.v_odom]])
        ud = np.array([[self.acc_imu], [self.w_imu]])
        return z, ud

    def publish_origin(self):
        """Publish GPS origin at 1Hz"""
        if self.long_origin is not None and self.lat_origin is not None:
            msg = NavSatFix()
            msg.latitude = self.lat_origin
            msg.longitude = self.long_origin
            self.pub_gps_origin_.publish(msg)

    def timer_callback(self):
        """Main EKF loop running at 50Hz"""
        # Wait for sensor data
        if not ((self.sub_imu or self.sub_gps) and self.sub_odom):
            self.get_logger().info(
                f"Waiting for sensors - IMU: {self.sub_imu}, GPS: {self.sub_gps}, Odom: {self.sub_odom}",
                throttle_duration_sec=2.0
            )
            return
        
        # Initialize EKF
        if not self.initialized:
            self.xEst[2, 0] = self.yaw_imu
            self.ekf = EKF(Q, R, self.rate_)
            self.initialized = True
            self.get_logger().info("EKF initialized")
        
        # Run EKF estimation
        z, ud = self.observation()
        self.xEst, self.PEst = self.ekf.estimate(self.xEst, self.PEst, z, ud, self.R)
        self.x_fusion = self.xEst[0, 0]
        self.y_fusion = self.xEst[1, 0]
        
        # Publish filtered odometry
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.pose.pose.position.x = self.xEst[0, 0]
        msg.pose.pose.position.y = self.xEst[1, 0]
        msg.pose.pose.position.z = 0.0

        q = quaternion_from_euler(self.roll, self.pitch, self.xEst[2, 0])
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]

        msg.twist.twist.linear.x = self.xEst[3, 0]
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = self.w_imu
        
        self.pub.publish(msg)

        # Publish filtered IMU
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'odom'
        imu_msg.orientation = msg.pose.pose.orientation
        imu_msg.orientation_covariance[0] = self.PEst[2, 0]
        self.pub_imu.publish(imu_msg)

        # Publish filtered GPS
        if self.long_origin is not None and self.lat_origin is not None:
            msg_gps = NavSatFix()
            msg_gps.header.stamp = self.get_clock().now().to_msg()
            msg_gps.header.frame_id = "sensor_link"
            msg_gps.latitude, msg_gps.longitude = self.xy2longlat(self.xEst[0, 0], self.xEst[1, 0])
            msg_gps.position_covariance[0] = self.PEst[0, 0]
            self.pub_gps.publish(msg_gps)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
