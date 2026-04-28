#include <iostream>
#include <random>
#include <cmath>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>                    // ← Thay thế ros/ros.h
#include <sensor_msgs/msg/imu.hpp>              // ← Thay thế sensor_msgs/Imu.h
#include <sensor_msgs/msg/nav_sat_fix.hpp>      // ← Thay thế sensor_msgs/NavSatFix.h
#include <nav_msgs/msg/odometry.hpp>            // ← Thay thế nav_msgs/Odometry.h
#include <geometry_msgs/msg/point.hpp>          // ← Thay thế geometry_msgs/Point.h
#include <tf2/LinearMath/Quaternion.h>          // ← Thay thế tf/transform_datatypes.h
#include <tf2/LinearMath/Matrix3x3.h>           // ← Thêm cho TF2
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // ← Thêm cho TF2 geometry
#include <GPS_Conversion/navsat_conversion.h>   // ← Giữ nguyên (pure C++)

#define RATE 50.0
#define DT 0.1
#define PI 3.141592653

double distance_gps2ori = 0.0;
double acc_offset = -0.03;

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
    
    // x_{t+1} = F@x_{t}+B@u_t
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
        (void)u; // u is not used in jacobF_B, but we keep it for consistency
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

    // observation model H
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

    pair<Vector4f, Matrix4f> ekf_estimation( Vector4f &xEst, 
                                             Matrix4f &PEst, 
                                             Vector3f z, 
                                             Vector2f u) {

        // Predict
        Vector4f xPred = motion_model(xEst, u);
        pair<Matrix4f, Matrix<float, 4, 2>> jacobF_B_result = jacobF_B(xPred, u);
        Matrix4f jF = jacobF_B_result.first;
        Matrix<float, 4, 2> jB = jacobF_B_result.second;
        Matrix4f PPred = jF * PEst * jF.transpose() + jB * Q * jB.transpose();

        // Correction
        Matrix<float, 3, 4> jH = jacobH();
        Vector3f zPred = observation_model(xPred);
        Vector3f y = z - zPred;
        Matrix3f S = jH * PPred * jH.transpose() + R;
        Matrix<float, 4, 3> K = PPred * jH.transpose() * S.inverse();
        xEst = xPred + K * y;
        PEst = (Matrix4f::Identity() - K * jH) * PPred;

        return make_pair(xEst, PEst);
    };

    pair<Vector4f, Matrix4f> estimate( Vector4f& xEst,
                                        Matrix4f& PEst,
                                        Vector3f& z,
                                        Vector2f& u,
                                        Matrix3f& R_) {
        R = R_;                                                        
        return ekf_estimation(xEst, PEst, z, u);
    }
};

class SensorFusion : public rclcpp::Node {  // ← Inherit từ rclcpp::Node thay vì standalone class
private:
    // ROS2 Subscribers (thay thế ros::Subscriber)
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    // ROS2 Publishers (thay thế ros::Publisher)
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_origin_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_utm_origin_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_gps_;

        // Member variables (sắp xếp theo thứ tự khởi tạo trong constructor)
    double x_utm_;
    double y_utm_;
    double roll_imu_;
    double pitch_imu_;
    double yaw_imu_;
    double acc_imu_;
    double w_imu_;
    bool sub_imu_;
    double v_odom_;
    bool sub_odom_;
    double long_origin_;
    double lat_origin_;
    double lat_;
    bool sub_gps_;
    double long_;
    bool flag_start_;
    double easting_ori_;
    double northing_ori_;
    double zone_number_ori_;
    string zone_letter_ori_;
    double easting_ori2odom_ori_;
    double northing_ori2odom_ori_;
    double x_fusion_;
    double y_fusion_;
    int rate_;
    Matrix2f Q_;
    Matrix3f R_;
    // rclcpp::Rate rate;  // ← Thay thế ros::Rate
    rclcpp::Rate rate_obj;  // ← Đổi tên thành rate_

public:
    SensorFusion(const Matrix2f& Q, const Matrix3f& R) : Node("sensor_fusion_node"),  // ← Constructor với Node name
                     x_utm_(0.0), y_utm_(0.0), roll_imu_(0.0), pitch_imu_(0.0), yaw_imu_(0.0),
                     acc_imu_(0.0), w_imu_(0.0), sub_imu_(false), v_odom_(0.0), sub_odom_(false),
                     long_origin_(std::nan("")), lat_origin_(std::nan("")), lat_(0.0), sub_gps_(false), long_(0.0),
                     flag_start_(false), easting_ori_(std::nan("")), northing_ori_(std::nan("")), zone_number_ori_(std::nan("")), zone_letter_ori_(""),
                     easting_ori2odom_ori_(0.0), northing_ori2odom_ori_(0.0), x_fusion_(0.0), y_fusion_(0.0), rate_(50), Q_(Q), R_(R), rate_obj(rate_) {

        // Initialize ROS2 subscribers (thay thế nh_.subscribe)
        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/ublox/fix", 100, std::bind(&SensorFusion::gps_callback, this, std::placeholders::_1));
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 100, std::bind(&SensorFusion::imu_callback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 100, std::bind(&SensorFusion::odom_callback, this, std::placeholders::_1));

        // Initialize ROS2 publishers (thay thế nh_.advertise)
        pub_ = this->create_publisher<nav_msgs::msg::Odometry>("ekf/odometry/filtered", 10);
        pub_gps_origin_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("ekf/gps/origin", 10);
        pub_utm_origin_ = this->create_publisher<geometry_msgs::msg::Point>("ekf/utm/origin", 10);
        pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("ekf/imu/filtered", 10);
        pub_gps_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("ekf/gps/filtered", 10);

        // Initialize rate
        // rate = rclcpp::Rate(rate_);
    }

    // void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {  // ← Thay đổi message type
    void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg) {  // ← Thay đổi từ SharedPtr sang ConstSharedPtr
        sub_imu_ = true;
        tf2::Quaternion orientation;  // ← Thay thế tf::Quaternion
        tf2::fromMsg(msg->orientation, orientation);  // ← Thay thế tf::quaternionMsgToTF
        tf2::Matrix3x3 mat(orientation);  // ← Thay thế tf::Matrix3x3
        mat.getRPY(roll_imu_, pitch_imu_, yaw_imu_);
        w_imu_ = msg->angular_velocity.z;
        acc_imu_ = msg->linear_acceleration.x;
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {  // ← Thay đổi message type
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
                latitude,longitude);
        return make_pair(longitude, latitude);
    }

    void gps_callback(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {  // ← Thay đổi message type
        sub_gps_ = true;
        double longitude = msg->longitude;
        double latitude = msg->latitude;

        if (msg->position_covariance[0] < 0.3) {
            if (isnan(long_origin_) || isnan(lat_origin_)) {
                long_origin_ = longitude;
                lat_origin_ = latitude;
                easting_ori2odom_ori_ = x_fusion_;
                northing_ori2odom_ori_ = y_fusion_;
            }
            if (isnan(easting_ori_) || isnan(northing_ori_) || zone_letter_ori_.empty()) {
                LLtoUTM(lat_origin_, long_origin_, northing_ori_, easting_ori_, zone_letter_ori_);
            }
        }

        if (msg->status.status == 4) {
            if (isnan(long_origin_) || isnan(lat_origin_)) {
                long_origin_ = longitude;
                lat_origin_ = latitude;
                easting_ori2odom_ori_ = x_fusion_;
                northing_ori2odom_ori_ = y_fusion_;
            }
            if (isnan(easting_ori_) || isnan(northing_ori_) || zone_letter_ori_.empty()) {
                LLtoUTM(lat_origin_, long_origin_, northing_ori_, easting_ori_, zone_letter_ori_);
            }
        }

        if (msg->status.status == 4) {
            R_(0, 0) = msg->position_covariance[0];
            R_(1, 1) = R_(0, 0);
        } else if (msg->status.status == 5) {
            R_(0, 0) = 1000.0;
            R_(1, 1) = R_(0, 0);
        } else {
            R_(0, 0) = 1000.0;
            R_(1, 1) = R_(0, 0);
        }

        if (isnan(easting_ori_) != 1 && isnan(northing_ori_) != 1) {
            pair<double, double> xy = longlat2xy(longitude, latitude);
            x_utm_ = xy.first + distance_gps2ori * cos(yaw_imu_);
            y_utm_ = xy.second + distance_gps2ori * sin(yaw_imu_);
        }
    }

    void pub_gps_origin() {
        auto msg = std::make_unique<sensor_msgs::msg::NavSatFix>();  // ← Thay thế message creation
        msg->latitude = lat_origin_;
        msg->longitude = long_origin_;
        pub_gps_origin_->publish(*msg);  // ← Thay thế publish method
    }

    void pub_utm_origin() {
        auto msg = std::make_unique<geometry_msgs::msg::Point>();  // ← Thay thế message creation
        msg->x = easting_ori_;
        msg->y = northing_ori_;
        pub_utm_origin_->publish(*msg);  // ← Thay thế publish method
    }

    void run() {
        RCLCPP_INFO(this->get_logger(), "EKF");  // ← Thay thế ROS_INFO

        while ((!(sub_imu_ && sub_gps_ && sub_odom_)) && rclcpp::ok()) {  // ← Thay thế ros::ok()
            RCLCPP_INFO(this->get_logger(), "imu: %d, gps: %d, odom: %d", sub_imu_, sub_gps_, sub_odom_);
            rclcpp::spin_some(this->get_node_base_interface());  // ← Thay thế ros::spinOnce()
            // rate.sleep();
            rate_obj.sleep();
        }
        RCLCPP_INFO(this->get_logger(), "EKF started");    
        Vector4f xEst = Vector4f::Zero();
        xEst(2) = yaw_imu_;
        Matrix4f PEst = Matrix4f::Identity();
        Vector3f z;
        Vector2f ud;
        tie(z, ud) = __observation();
        EKF ekf(Q_, R_, rate_);

        double timer = this->now().seconds();  // ← Thay thế ros::Time::now().toSec()
        while (rclcpp::ok()) {  // ← Thay thế ros::ok()

            tie(z, ud) = __observation();
            tie(xEst, PEst) = ekf.estimate(xEst, PEst, z, ud, R_);
            x_fusion_ = xEst(0);
            y_fusion_ = xEst(1);

            auto msg = std::make_unique<nav_msgs::msg::Odometry>();  // ← Thay thế message creation
            msg->pose.pose.position.x = xEst(0);
            msg->pose.pose.position.y = xEst(1);
            msg->pose.pose.position.z = 0.0;

            tf2::Quaternion q;  // ← Thay thế tf::Quaternion
            q.setRPY(roll_imu_, pitch_imu_, xEst(2));
            msg->pose.pose.orientation = tf2::toMsg(q);  // ← Thay thế tf::quaternionTFToMsg

            msg->twist.twist.linear.x = xEst(3);
            msg->twist.twist.linear.y = 0.0;
            msg->twist.twist.linear.z = 0.0;

            msg->twist.twist.angular.x = 0.0;
            msg->twist.twist.angular.y = 0.0;
            msg->twist.twist.angular.z = w_imu_;
            msg->header.frame_id = "odom";
            msg->header.stamp = this->now();  // ← Thay thế ros::Time::now()

            auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();  // ← Thay thế message creation
            imu_msg->header.frame_id = "odom";
            imu_msg->header.stamp = this->now();  // ← Thay thế ros::Time::now()
            imu_msg->orientation = msg->pose.pose.orientation;
            imu_msg->orientation_covariance[0] = PEst(2, 0);

            pub_imu_->publish(*imu_msg);  // ← Thay thế publish method
            pub_->publish(*msg);  // ← Thay thế publish method

            if (isnan(long_origin_) != 1 && isnan(lat_origin_) != 1) {
                auto msg_gps = std::make_unique<sensor_msgs::msg::NavSatFix>();  // ← Thay thế message creation
                msg_gps->header.frame_id = "sensor_link";
                msg_gps->header.stamp = this->now();  // ← Thay thế ros::Time::now()
                pair<double, double> longlat = xy2longlat(xEst(0), xEst(1));
                msg_gps->latitude = longlat.second;
                msg_gps->longitude = longlat.first;
                msg_gps->position_covariance[0] = PEst(0, 0);
                pub_gps_->publish(*msg_gps);  // ← Thay thế publish method
            }

            // Publish origin
            if (this->now().seconds() - timer > 1.0) {  // ← Thay thế ros::Time::now().toSec()
                pub_gps_origin();
                timer = this->now().seconds();  // ← Thay thế ros::Time::now().toSec()
            }
            rclcpp::spin_some(this->get_node_base_interface());  // ← Thay thế ros::spinOnce()
            // rate.sleep();
            rate_obj.sleep();
        }
    }

    pair<Vector3f, Vector2f> __observation() {
        Vector3f z;
        z << x_utm_, y_utm_, v_odom_;

        Vector2f ud;
        ud << acc_imu_, w_imu_; // IMU data

        return make_pair(z, ud);
    }

};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);  // ← Thay thế ros::init()

    Matrix2f Q;
    Q << 0.1, 0.0,
        0.0, pow(PI/180.0, 2);

    Matrix3f R;
    R << pow(1000, 2), 0.0,           0.0,
        0.0,          pow(1000, 2),  0.0,
        0.0,          0.0,           pow(0.01, 2);

    auto sensor_fusion = std::make_shared<SensorFusion>(Q, R);  // ← Thay thế object creation
    sensor_fusion->run();
    return 0;
}
