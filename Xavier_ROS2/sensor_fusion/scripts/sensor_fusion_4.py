#!/usr/bin/env python3

import rclpy  # ← Thay thế rospy
from rclpy.node import Node  # ← Thêm Node class
import utm
from sensor_msgs.msg import Imu, NavSatFix  # ← Giữ nguyên (format không đổi)
from nav_msgs.msg import Odometry  # ← Giữ nguyên
from geometry_msgs.msg import Point  # ← Giữ nguyên
from tf_transformations import euler_from_quaternion, quaternion_from_euler  # ← Thay thế tf.transformations
import numpy as np
import math
import time
from scipy.linalg import inv

distance_gps2ori = 0.0

# Covariance for EKF simulation
Q = np.diag([
    1.0,
    np.deg2rad(1.0)  # variance of yaw_rate
])**2  # predict state
R = np.diag([1000,1000,0.1])**2 # Observation x,y position covariance

acc_offset = -0.03

class EKF:
    def __init__(self, Q, R, rate = 50.0):
        # Covariance for EKF simulation
        self.Q = Q
        self.R = R # Observation x,y position covariance
        self.dt = 1.0/rate
    
    def __motion_model(self, x, u):
        """    
        motion model
        x_{t+1} = x_t + v*dt*cos(yaw)
        y_{t+1} = y_t + v*dt*sin(yaw)
        yaw_{t+1} = yaw_{t} + w*dt
        v_{t+1} = v{t}+a*dt 

        x = [x,y,yaw,v]
        u = [a,w]
        """
        F = np.array([[1.0 , 0   ,    0,  math.cos(x[2,0]) * self.dt],
                      [0   , 1.0 ,    0,  math.sin(x[2,0]) * self.dt], 
                      [0   , 0   ,  1.0,                           0],
                      [0   , 0   ,  0.0,                           1.0]])

        B = np.array([[0.0, 0.0],
                    [0.0, 0.0],
                    [0.0 , self.dt],
                    [self.dt , 0.0]])

        x =  np.dot(F,x) + np.dot(B,u)

        return x

    def __jacob_f_b(self, x, u):
        """
        Jacobian of Motion Model
        motion model
        x_{t+1} = x_t+v*dt*cos(yaw)
        y_{t+1} = y_t+v*dt*sin(yaw)
        yaw_{t+1} = yaw_{t} + w*dt
        v_{t+1} = v{t}+a*dt
        so
        dx/dyaw = -v*dt*sin(yaw)
        dx/dv = dt*cos(yaw)
        dy/dv = dt*sin(yaw)
        """
        yaw = x[2, 0]
        v = x[3, 0]
        jF = np.array([[1.0, 0.0, - self.dt * math.sin(yaw) * v , self.dt * math.cos(yaw)],
                       [0.0, 1.0,   self.dt * math.cos(yaw) * v , self.dt * math.sin(yaw)],
                       [0.0, 0.0,  1.0                        ,                    0.0  ],
                       [0.0, 0.0,  0.0                        ,                    1.0  ]])
        jB = np.array([[0, 0],
                       [0, 0],
                       [0,self.dt],
                       [self.dt,0]])
       
        return jF, jB

    def __jacob_h(self):
        # Jacobian of Observation Model
        jH = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1]])
        return jH

    def __observation_model(self,x):
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1]
        ])

        z = np.dot(H ,x)

        return z 

    def __ekf_estimation(self, xEst, PEst, z, u):
        #  Predict
        xPred = self.__motion_model(xEst, u)
        jF,jB = self.__jacob_f_b(xEst, u)
        PPred = np.dot(jF,np.dot(PEst , jF.T)) + np.dot(jB , np.dot(self.Q , jB.T))

        #  Update
        jH = self.__jacob_h()
        zPred = self.__observation_model(xPred) 
        y = z - zPred
        S = np.dot(jH, np.dot(PPred,jH.T)) + self.R
        K = np.dot(PPred , np.dot(jH.T,inv(S)))
        xEst = xPred +  np.dot(K , y)
        PEst = np.dot((np.eye(len(xEst)) - np.dot(K , jH)) , PPred)
        return xEst, PEst

    def estimate(self, xEst, PEst, z, u, R):
        self.R = R
        return self.__ekf_estimation( xEst, PEst, z, u)

class SensorFusion(Node):  # ← Inherit từ Node thay vì standalone class
    def __init__(self):
        super().__init__('sensor_fusion_node')  # ← Khởi tạo Node với tên
        
        self.x_utm = 0.0
        self.y_utm = 0.0
        self.roll_imu = 0.0
        self.pitch_imu = 0.0
        self.yaw_imu = 0.0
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

        # ROS2 Subscribers (thay thế rospy.Subscriber)
        self.gps_sub = self.create_subscription(NavSatFix, '/ublox/fix', self.gps_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # ROS2 Publishers (thay thế rospy.Publisher)
        self.pub = self.create_publisher(Odometry, "ekf/odometry/filtered", 10)
        self.pub_gps_origin_ = self.create_publisher(NavSatFix, "ekf/gps/origin", 10)
        self.pub_utm_origin_ = self.create_publisher(Point, "ekf/utm/origin", 10)
        self.pub_gps = self.create_publisher(NavSatFix, "ekf/gps/filtered", 10)
        self.pub_imu = self.create_publisher(Imu, "ekf/imu/filtered", 10)

        self.rate_ = 30  # Reduced from 50Hz to 30Hz for CPU optimization
        self.rate = self.create_rate(self.rate_)  # ← Thay thế rospy.Rate
        
        # Optimization: Throttle publishing
        self.last_publish_time = time.time()
        self.publish_interval = 0.05  # 20Hz effective publish rate
    
    def imu_callback(self, msg):
        self.sub_imu = True
        orientation_q = msg.orientation
        list_q = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            # Convert quaternion to euler angles using transforms3d
        # euler_angles = quat2euler(list_q, 'sxyz')  # 'sxyz' for roll, pitch, yaw
        # self.roll, self.pitch, self.yaw_imu = euler_angles
        self.roll, self.pitch, self.yaw_imu = euler_from_quaternion(list_q)
        self.w_imu = msg.angular_velocity.z
        self.acc_imu = msg.linear_acceleration.x 

    def odom_callback(self, msg):
        self.sub_odom = True
        self.v_odom = msg.twist.twist.linear.x 
    
    def longlat2xy(self, long, lat):
        """ Convert longitude latitude to UTM """
        easting, northing, ZONE_NUMBER, ZONE_LETTER = utm.from_latlon(lat, long)
        x = easting - self.easting_ori + self.easting_ori2odom_ori
        y = northing - self.northing_ori + self.northing_ori2odom_ori
        return x, y
    
    def xy2longlat(self, x, y):
        return utm.to_latlon(x + self.easting_ori - self.easting_ori2odom_ori, 
                           y + self.northing_ori - self.northing_ori2odom_ori, 
                           self.zone_number_ori, self.zone_letter_ori)

    def gps_callback(self, msg):
        self.sub_gps = True
        long = msg.longitude
        lat = msg.latitude
        
        if msg.position_covariance[0] < 0.3:
            if self.long_origin == None or self.lat_origin == None:
                self.long_origin = long
                self.lat_origin = lat
                self.easting_ori2odom_ori = self.x_fusion
                self.northing_ori2odom_ori = self.y_fusion
            if self.easting_ori == None or self.northing_ori == None or self.zone_number_ori == None or self.zone_letter_ori == None:
                self.easting_ori, self.northing_ori, self.zone_number_ori, self.zone_letter_ori = utm.from_latlon(self.lat_origin, self.long_origin)
        
        if msg.status.status == 4:
            if self.long_origin == None or self.lat_origin == None:
                self.long_origin = long
                self.lat_origin = lat
                self.easting_ori2odom_ori = self.x_fusion
                self.northing_ori2odom_ori = self.y_fusion
            if self.easting_ori == None or self.northing_ori == None or self.zone_number_ori == None or self.zone_letter_ori == None:
                self.easting_ori, self.northing_ori, self.zone_number_ori, self.zone_letter_ori = utm.from_latlon(self.lat_origin, self.long_origin)
            
        if msg.status.status == 4:
            R[0,0] = msg.position_covariance[0]
            R[1,1] = R[0,0]
        elif msg.status.status == 5:
            R[0,0] = 1000
            R[1,1] = R[0,0]
        else:
            R[0,0] = 1000
            R[1,1] = R[0,0]

        if self.easting_ori != None and self.northing_ori != None:
            self.x_utm, self.y_utm = self.longlat2xy(long, lat)
            self.x_utm = self.x_utm + distance_gps2ori * math.cos(self.yaw_imu)
            self.y_utm = self.y_utm + distance_gps2ori * math.sin(self.yaw_imu)
    
    def __observation(self):
        z = np.array([[self.x_utm],[self.y_utm],[self.v_odom]])
        ud = np.array([[self.acc_imu],[self.w_imu]]) #IMU
        return z, ud

    def pub_gps_origin(self):
        msg = NavSatFix()
        msg.latitude = self.lat_origin
        msg.longitude = self.long_origin
        self.pub_gps_origin_.publish(msg)

    def pub_utm_origin(self):
        msg = Point()
        msg.x = self.easting_ori
        msg.y = self.northing_ori
        self.pub_utm_origin_.publish(msg)

    def run(self):
        self.get_logger().info("EKF")  # ← Thay thế print với Node logger
        
        while (not ((self.sub_imu or self.sub_gps) and self.sub_odom)) and rclpy.ok():  # ← Thay thế rospy.is_shutdown()
            self.get_logger().info(f"imu: {self.sub_imu}, gps: {self.sub_gps}, odom: {self.sub_odom}")  # ← Thay thế print
            self.rate.sleep()
        
        self.get_logger().info("EKF started")  # ← Thay thế print
        
        xEst = np.zeros((4, 1))
        xEst[2,0] = self.yaw_imu
        PEst = np.eye(4)
        z, ud = self.__observation()
        ekf = EKF(Q, R, self.rate_) 
        
        timer = self.get_clock().now().nanoseconds / 1e9  # ← Thay thế rospy.get_time()
        # timer = self.get_clock().now()
        
        while rclpy.ok():  # ← Thay thế rospy.is_shutdown()
            
            z, ud = self.__observation()
            xEst, PEst = ekf.estimate(xEst, PEst, z, ud, R)
            self.x_fusion = xEst[0,0]
            self.y_fusion = xEst[1,0]
            
            # Throttle publishing to reduce CPU load
            current_time = time.time()
            if current_time - self.last_publish_time < self.publish_interval:
                self.rate.sleep()
                continue
            self.last_publish_time = current_time
            
            msg = Odometry()
            msg.pose.pose.position.x = xEst[0,0]
            msg.pose.pose.position.y = xEst[1,0] 
            msg.pose.pose.position.z = 0.0

                # Convert euler to quaternion using transforms3d
            # q = euler2quat(self.roll, self.pitch, xEst[2,0], 'sxyz')
            # msg.pose.pose.orientation.x = q[1]  # transforms3d returns [w, x, y, z]
            # msg.pose.pose.orientation.y = q[2]
            # msg.pose.pose.orientation.z = q[3]
            # msg.pose.pose.orientation.w = q[0]
            q = quaternion_from_euler(self.roll, self.pitch, xEst[2,0])
            msg.pose.pose.orientation.x = q[0]
            msg.pose.pose.orientation.y = q[1]
            msg.pose.pose.orientation.z = q[2]
            msg.pose.pose.orientation.w = q[3]

            msg.twist.twist.linear.x = xEst[3,0]
            msg.twist.twist.linear.y = 0.0
            msg.twist.twist.linear.z = 0.0

            msg.twist.twist.angular.x = 0.0
            msg.twist.twist.angular.y = 0.0
            msg.twist.twist.angular.z = self.w_imu
            msg.header.frame_id = "odom"
            msg.header.stamp = self.get_clock().now().to_msg()  # ← Thay thế timestamp
            
            imu_msg = Imu()
            imu_msg.header.frame_id = 'odom'
            imu_msg.header.stamp = self.get_clock().now().to_msg()  # ← Thay thế timestamp
            imu_msg.orientation = msg.pose.pose.orientation
            imu_msg.orientation_covariance[0] = PEst[2,0]
            self.pub_imu.publish(imu_msg)
            self.pub.publish(msg)

            if self.long_origin != None and self.lat_origin != None:
                msg_gps = NavSatFix()
                msg_gps.header.frame_id = "sensor_link"
                msg_gps.header.stamp = self.get_clock().now().to_msg()  # ← Thay thế timestamp
                msg_gps.latitude, msg_gps.longitude = self.xy2longlat(xEst[0,0], xEst[1,0])
                msg_gps.position_covariance[0] = PEst[0,0]
                self.pub_gps.publish(msg_gps)

            # Publish origin  
            current_time = self.get_clock().now().nanoseconds / 1e9  # ← Thay thế rospy.get_time()
            if current_time - timer > 1:  # publish 1hz
                self.pub_gps_origin()
                # self.pub_utm_origin()
                timer = current_time  # ← Thay thế rospy.get_time()
            
            self.rate.sleep()

def main(args=None):
    rclpy.init(args=args)  # ← Thay thế rospy.init_node()
    
    try:
        fusion = SensorFusion()
        fusion.run()
    except KeyboardInterrupt:  # ← Thay thế rospy.ROSInterruptException
        pass
    finally:
        fusion.destroy_node()  # ← Thêm cleanup
        rclpy.shutdown()  # ← Thêm shutdown

if __name__=='__main__':
    main()