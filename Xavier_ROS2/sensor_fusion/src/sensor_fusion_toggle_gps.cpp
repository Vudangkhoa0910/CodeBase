/**
 * Sensor Fusion with GPS Toggle - ROS2 Port
 * 
 * Ported from ROS1 bulldog01: sensor_fusion_toggle_gps.cpp
 * 
 * Features:
 * - EKF-based sensor fusion (IMU + GPS + Odometry)
 * - Toggle GPS on/off via /fusion_gps_enable topic
 * - Publishes fused odometry to /ekf/odometry/filtered
 */

#include <iostream>
#include <random>
#include <cmath>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <GPS_Conversion/navsat_conversion.h>

#define RATE 50.0
#define DT 0.1
#define PI 3.141592653

using namespace std;
using namespace Eigen;
using namespace NavsatConversions;

class EKF {
private:
    Matrix2f Q;
    Matrix3f R;
    double dt;
public:
    EKF(Matrix2f Q_, Matrix3f R_, double rate) : Q(Q_), R(R_), dt(1.0 / rate) {}
    
    Vector4f motion_model(Vector4f x, Vector2f u) {
        Matrix4f F_;
        F_ <<   1.0, 0.0, 0.0, cos(x(2)) * dt,
                0.0, 1.0, 0.0, sin(x(2)) * dt,
                0.0, 0.0, 1.0,            0.0,
                0.0, 0.0, 0.0,            1.0;

        Matrix<float, 4, 2> B_;
        B_ <<   0.0, 0.0,
                0.0, 0.0,
                0.0,  dt,
                 dt, 0.0;

        return F_ * x + B_ * u;
    };

    pair<Matrix4f, Matrix<float, 4, 2>> jacobF_B(Vector4f x, Vector2f u) {
        Matrix4f jF_ = Matrix4f::Identity();
        float yaw = x(2);
        float v = x(3);
        jF_ <<  1.0, 0.0, -dt * sin(yaw) * v, dt * cos(yaw),
                0.0, 1.0,  dt * cos(yaw) * v, dt * sin(yaw),
                0.0, 0.0,                1.0,           0.0,
                0.0, 0.0,                0.0,           1.0;

        Matrix<float, 4, 2> jB_;
        jB_ <<  0.0, 0.0,
                0.0, 0.0,
                0.0,  dt,
                 dt, 0.0;

        return make_pair(jF_, jB_);
    };

    Vector3f observation_model(Vector4f x) {
        Matrix<float, 3, 4> H_;
        H_ <<   1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0;
        return H_ * x;
    };

    Matrix<float, 3, 4> jacobH() {
        Matrix<float, 3, 4> jH_;
        jH_ <<  1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0;
        return jH_;
    };

    pair<Vector4f, Matrix4f> ekf_estimation(Vector4f &xEst, 
                                           Matrix4f &PEst, 
                                           Vector3f z, 
                                           Vector2f u) {
        Vector4f xPred = motion_model(xEst, u);
        pair<Matrix4f, Matrix<float, 4, 2>> jacobF_B_result = jacobF_B(xPred, u);
        Matrix4f jF = jacobF_B_result.first;
        Matrix<float, 4, 2> jB = jacobF_B_result.second;
        Matrix4f PPred = jF * PEst * jF.transpose() + jB * Q * jB.transpose();

        Matrix<float, 3, 4> jH = jacobH();
        Vector3f zPred = observation_model(xPred);
        Vector3f y = z - zPred;
        Matrix3f S = jH * PPred * jH.transpose() + R;
        Matrix<float, 4, 3> K = PPred * jH.transpose() * S.inverse();
        xEst = xPred + K * y;
        PEst = (Matrix4f::Identity() - K * jH) * PPred;

        return make_pair(xEst, PEst);
    };

    pair<Vector4f, Matrix4f> estimate(Vector4f& xEst,
                                      Matrix4f& PEst,
                                      Vector3f& z,
                                      Vector2f& u,
                                      Matrix3f& R_) {
        R = R_;                                                        
        return ekf_estimation(xEst, PEst, z, u);
    }
};

class SensorFusionToggleGps : public rclcpp::Node {
private:
    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gps_enable_sub_;

    // Publishers
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_origin_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_utm_origin_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;

    // State variables
    double x_utm_ = 0.0;
    double y_utm_ = 0.0;
    double roll_imu_ = 0.0;
    double pitch_imu_ = 0.0;
    double yaw_imu_ = 0.0;
    double acc_imu_ = 0.0;
    double w_imu_ = 0.0;
    double v_odom_ = 0.0;

    bool sub_imu_ = false;
    bool sub_odom_ = false;
    bool sub_gps_ = false;
    bool gps_enabled_ = true;  // Default to GPS enabled
    
    double long_origin_ = std::nan("");
    double lat_origin_ = std::nan("");
    double lat_ = 0.0;
    double long_ = 0.0;

    bool flag_start_ = false;
    double easting_ori_ = std::nan("");
    double northing_ori_ = std::nan("");
    double zone_number_ori_ = std::nan("");
    string zone_letter_ori_ = "";
    double easting_ori2odom_ori_ = 0.0;
    double northing_ori2odom_ori_ = 0.0;
    double x_fusion_ = 0.0;
    double y_fusion_ = 0.0;
    double distance_gps2ori_ = 0.0;
    double acc_offset_ = -0.03;
    int rate_ = 50;
    Matrix2f Q_;
    Matrix3f R_;
    
    // EKF state
    Vector4f xEst_;
    Matrix4f PEst_;
    std::unique_ptr<EKF> ekf_;

public:
    SensorFusionToggleGps() : Node("sensor_fusion_toggle_gps_node") {
        // Initialize covariance matrices
        Q_ << 0.1, 0.0,
              0.0, pow(PI/180.0, 2);

        R_ << pow(1000, 2), 0.0,           0.0,
              0.0,          pow(1000, 2),  0.0,
              0.0,          0.0,           pow(0.01, 2);

        // Subscribers
        // V22-perf: QoS depth 100→10 — giảm DDS queue overhead trên ARM
        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/ublox/fix", 10, std::bind(&SensorFusionToggleGps::gps_callback, this, std::placeholders::_1));
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, std::bind(&SensorFusionToggleGps::imu_callback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&SensorFusionToggleGps::odom_callback, this, std::placeholders::_1));
        gps_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/fusion_gps_enable", 10, std::bind(&SensorFusionToggleGps::gps_enable_callback, this, std::placeholders::_1));

        // Publishers
        pub_ = this->create_publisher<nav_msgs::msg::Odometry>("ekf/odometry/filtered", 10);
        pub_gps_origin_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("ekf/gps/origin", 10);
        pub_utm_origin_ = this->create_publisher<geometry_msgs::msg::Point>("ekf/utm/origin", 10);
        pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("ekf/imu/filtered", 10);
        pub_gps_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("ekf/gps/filtered", 10);

        // Initialize EKF
        ekf_ = std::make_unique<EKF>(Q_, R_, rate_);
        xEst_ = Vector4f::Zero();
        PEst_ = Matrix4f::Identity();

        // Timer at 50Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000 / rate_),
            std::bind(&SensorFusionToggleGps::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "Sensor Fusion Toggle GPS node started");
    }

private:
    void gps_enable_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        gps_enabled_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "GPS %s", gps_enabled_ ? "ENABLED" : "DISABLED");
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        sub_imu_ = true;
        tf2::Quaternion q(
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z,
            msg->orientation.w);
        tf2::Matrix3x3 m(q);
        m.getRPY(roll_imu_, pitch_imu_, yaw_imu_);
        w_imu_ = msg->angular_velocity.z;
        acc_imu_ = msg->linear_acceleration.x;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        sub_odom_ = true;
        v_odom_ = msg->twist.twist.linear.x;
    }

    pair<double, double> longlat2xy(double longitude, double latitude) {
        double x, y;
        double easting, northing;
        string zone;
        LLtoUTM(latitude, longitude, northing, easting, zone);
        x = easting - easting_ori_ + easting_ori2odom_ori_;
        y = northing - northing_ori_ + northing_ori2odom_ori_;
        return make_pair(x, y);
    }

    pair<double, double> xy2longlat(double x, double y) {
        double longitude, latitude;
        UTMtoLL(northing_ori_ + y - northing_ori2odom_ori_,
                easting_ori_ + x - easting_ori2odom_ori_, 
                zone_letter_ori_,
                latitude, longitude);
        return make_pair(longitude, latitude);
    }

    void gps_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        if (!gps_enabled_) {
            sub_gps_ = false;
            return;
        }
        sub_gps_ = true;
        double longitude = msg->longitude;
        double latitude = msg->latitude;

        // ── GPS origin initialization ─────────────────────────────────
        // Set origin when GPS has a valid fix with reasonable accuracy.
        // Conditions (any one is sufficient):
        //   (1) RTK Fixed (status==4) — best accuracy
        //   (2) position_covariance[0] < 0.3 — h_acc < 0.55m (RTK Float level)
        //   (3) status >= 1 && cov < 5.0 — regular GPS fix with h_acc < 2.2m
        // Condition (3) ensures origin is set even without RTK corrections,
        // so EKF publishes /ekf/gps/filtered and routed_map works immediately.
        // Origin only needs to be "close enough" — EKF refines position over time.
        double cov = msg->position_covariance[0];
        bool can_init_origin = (
            msg->status.status == 4 ||              // RTK Fixed
            cov < 0.3 ||                            // High precision
            (msg->status.status >= 1 && cov < 5.0)  // Regular valid GPS fix
        );
        if (can_init_origin) {
            if (isnan(long_origin_) || isnan(lat_origin_)) {
                long_origin_ = longitude;
                lat_origin_ = latitude;
                easting_ori2odom_ori_ = x_fusion_;
                northing_ori2odom_ori_ = y_fusion_;
                RCLCPP_INFO(this->get_logger(),
                    "GPS origin set: lat=%.7f lon=%.7f (status=%d cov=%.4f)",
                    lat_origin_, long_origin_,
                    msg->status.status, msg->position_covariance[0]);
            }
            if (isnan(easting_ori_) || isnan(northing_ori_) || zone_letter_ori_.empty()) {
                LLtoUTM(lat_origin_, long_origin_, northing_ori_, easting_ori_, zone_letter_ori_);
            }
        }

        // ── Match ROS1 exactly: measurement noise R ──────────────────────
        // ROS1: Only trust GPS position when RTK Fixed (status==4)
        // All other modes: R=1000 → EKF ignores GPS position (dead-reckoning)
        if (msg->status.status == 4) {  // RTK Fixed — trust GPS
            R_(0, 0) = msg->position_covariance[0];
            R_(1, 1) = R_(0, 0);
        } else if (msg->status.status == 5) {  // RTK Float
            R_(0, 0) = 1000.0;
            R_(1, 1) = R_(0, 0);
        } else {  // Normal GPS — R=1000 (match ROS1)
            R_(0, 0) = 1000.0;
            R_(1, 1) = R_(0, 0);
        }

        if (!isnan(easting_ori_) && !isnan(northing_ori_)) {
            pair<double, double> xy = longlat2xy(longitude, latitude);
            x_utm_ = xy.first + distance_gps2ori_ * cos(yaw_imu_);
            y_utm_ = xy.second + distance_gps2ori_ * sin(yaw_imu_);
        }
    }

    void pub_gps_origin_msg() {
        sensor_msgs::msg::NavSatFix msg;
        msg.latitude = lat_origin_;
        msg.longitude = long_origin_;
        pub_gps_origin_->publish(msg);
    }

    void pub_utm_origin_msg() {
        geometry_msgs::msg::Point msg;
        msg.x = easting_ori_;
        msg.y = northing_ori_;
        pub_utm_origin_->publish(msg);
    }

    pair<Vector3f, Vector2f> get_observation() {
        Vector3f z;
        // Only use GPS observation when origin is valid (easting_ori_ set).
        // Before origin is set, x_utm_/y_utm_ are 0 — using them would
        // pull EKF position toward coordinate origin, causing huge drift.
        if (gps_enabled_ && sub_gps_ && !isnan(easting_ori_)) {
            z << x_utm_, y_utm_, v_odom_;
        } else {
            z << x_fusion_, y_fusion_, v_odom_; // Pure dead-reckoning
        }

        Vector2f ud;
        ud << acc_imu_, w_imu_;

        return make_pair(z, ud);
    }

    void timer_callback() {
        // Wait for IMU and Odom data
        if (!(sub_imu_ && sub_odom_)) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "Waiting for sensors: imu=%d, gps=%d, odom=%d", sub_imu_, sub_gps_, sub_odom_);
            return;
        }

        // Initialize yaw from IMU on first run
        static bool first_run = true;
        if (first_run) {
            xEst_(2) = yaw_imu_;
            first_run = false;
            RCLCPP_INFO(this->get_logger(), "EKF started");
        }

        // Get observation
        Vector3f z;
        Vector2f ud;
        tie(z, ud) = get_observation();

        // Run EKF
        tie(xEst_, PEst_) = ekf_->estimate(xEst_, PEst_, z, ud, R_);

        // Match ROS1 exactly: NO yaw override.
        // ROS1 lets EKF estimate yaw from gyro integration + motion model.
        // Previous yaw override (xEst_(2) = yaw_imu_) corrupted PEst matrix,
        // causing Kalman gain K → 0 → GPS corrections ignored → 75m drift.

        x_fusion_ = xEst_(0);
        y_fusion_ = xEst_(1);

        // Publish odometry
        nav_msgs::msg::Odometry msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "odom";
        msg.pose.pose.position.x = xEst_(0);
        msg.pose.pose.position.y = xEst_(1);
        msg.pose.pose.position.z = 0.0;

        // Match ROS1 exactly: publish yaw-only quaternion (roll=pitch=0).
        // ROS1 uses tf::createQuaternionMsgFromYaw(xEst(2)) which ignores roll/pitch.
        // Including roll/pitch would slightly alter the yaw extracted by downstream
        // consumers (routed_map_publisher) via euler_from_quaternion.
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, xEst_(2));
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        msg.pose.pose.orientation.w = q.w();

        msg.twist.twist.linear.x = xEst_(3);
        msg.twist.twist.linear.y = 0.0;
        msg.twist.twist.linear.z = 0.0;
        msg.twist.twist.angular.x = 0.0;
        msg.twist.twist.angular.y = 0.0;
        msg.twist.twist.angular.z = w_imu_;

        pub_->publish(msg);

        // Publish filtered IMU
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = this->now();
        imu_msg.header.frame_id = "odom";
        imu_msg.orientation = msg.pose.pose.orientation;
        imu_msg.orientation_covariance[0] = PEst_(2, 0);
        pub_imu_->publish(imu_msg);

        // Publish filtered GPS
        if (!isnan(easting_ori_) && !isnan(northing_ori_)) {
            sensor_msgs::msg::NavSatFix msg_gps;
            msg_gps.header.stamp = this->now();
            msg_gps.header.frame_id = "sensor_link";
            pair<double, double> longlat = xy2longlat(xEst_(0), xEst_(1));
            msg_gps.latitude = longlat.second;
            msg_gps.longitude = longlat.first;
            // Publish BOTH X and Y covariance from EKF state estimate.
            // route_planner reads: error = (cov[0] + cov[4]) * 0.5
            msg_gps.position_covariance[0] = PEst_(0, 0);  // X variance — match ROS1 exactly
            // NOTE: ROS1 does NOT set position_covariance[4].
            // route_planner: error = (cov[0] + cov[4]) * 0.5 = PEst(0,0) / 2
            // Setting cov[4] would double the computed error vs ROS1,
            // delaying NORMAL→GPS mode by ~14s on startup without RTK.
            pub_gps_->publish(msg_gps);
        }

        // Publish origin periodically
        static auto last_origin_pub = this->now();
        if ((this->now() - last_origin_pub).seconds() > 1.0) {
            if (!isnan(long_origin_) && !isnan(lat_origin_)) {
                pub_gps_origin_msg();
            }
            last_origin_pub = this->now();
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SensorFusionToggleGps>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
