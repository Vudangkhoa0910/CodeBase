#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <chrono>
#include <sensor_msgs/msg/imu.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>
#include "BNO08X.h"

Serial ser;

class Bno08xNode : public rclcpp::Node
{
    public:
        Bno08xNode() : Node("ros2_imu_bno08x_node"){
            std::string node_name = this->get_name();
            this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
            serial_port = this->get_parameter("port").as_string();
            RCLCPP_INFO(this->get_logger(), "Serial port: %s", serial_port.c_str());
            imu_pub = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
            
            // Initialize diagnostic updater
            diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(this);
            diagnostic_updater_->setHardwareID("BNO08X_IMU");
            diagnostic_updater_->add("IMU Connection", this, &Bno08xNode::checkConnection);
            diagnostic_updater_->add("IMU Calibration", this, &Bno08xNode::checkCalibration);
            diagnostic_updater_->add("IMU Data Rate", this, &Bno08xNode::checkDataRate);
            
            // Timer to update diagnostics at 1Hz
            diagnostic_timer_ = this->create_wall_timer(
                std::chrono::seconds(1),
                [this]() { diagnostic_updater_->force_update(); }
            );
            
            last_imu_time_ = this->get_clock()->now();
            imu_msg_count_ = 0;
            is_connected_ = false;
            calibration_status_ = 0;
        }

        void setReports(void){
            RCLCPP_INFO(this->get_logger(), "Setting desired reports\n");
            if (! bno08x.enableReport(SH2_ROTATION_VECTOR,20000U)) {
                RCLCPP_ERROR(this->get_logger(), "Could not enable game vector\n");
            }
            if (! bno08x.enableReport(SH2_LINEAR_ACCELERATION,20000U)) {
                RCLCPP_ERROR(this->get_logger(), "Could not enable linear acceleration\n");
            }
            if (! bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED,20000U)) {
                RCLCPP_ERROR(this->get_logger(), "Could not enable gyroscope calibrated\n");
            }
        }

        void run() {
            if (ser.openSerial(serial_port.c_str(),B3000000) == -1) {
                is_connected_ = false;
                return;
            }

            if (!bno08x.begin_UART(&ser,0)) {
                RCLCPP_ERROR(this->get_logger(), "Failed to find BNO08x chip");
                is_connected_ = false;
                return;
            }
            else {
                RCLCPP_INFO(this->get_logger(), "BNO08x Found!");
                is_connected_ = true;
            }
    
            for (int n = 0; n < bno08x.prodIds.numEntries; n++) {
                RCLCPP_INFO(this->get_logger(), "Part %d Version : %d.%d.%d  Build %d",
                    bno08x.prodIds.entry[n].swPartNumber,
                    bno08x.prodIds.entry[n].swVersionMajor,
                    bno08x.prodIds.entry[n].swVersionMinor,
                    bno08x.prodIds.entry[n].swVersionPatch,
                    bno08x.prodIds.entry[n].swBuildNumber);
            }

            setReports();
            RCLCPP_INFO(this->get_logger(), "Reading events");
            usleep(100000);
            imu_msg.header.frame_id="imu";

            while (rclcpp::ok()) {
                int status = bno08x.getSensorEvent(&sensorValue);
                if ( status < 0 ) {
                    break;
                }
                if ( status == 0 ) {
                    continue;
                }
                switch (sensorValue.sensorId) {
                    case SH2_GYROSCOPE_CALIBRATED:
                        imu_msg.angular_velocity.x = sensorValue.un.gyroscope.x;
                        imu_msg.angular_velocity.y = sensorValue.un.gyroscope.y;
                        imu_msg.angular_velocity.z = sensorValue.un.gyroscope.z;
                        break;
                
                    case SH2_LINEAR_ACCELERATION:
                        imu_msg.linear_acceleration.x = sensorValue.un.linearAcceleration.x;
                        imu_msg.linear_acceleration.y = sensorValue.un.linearAcceleration.y;
                        imu_msg.linear_acceleration.z = sensorValue.un.linearAcceleration.z;
                        break;

                    case SH2_ROTATION_VECTOR:
                    {
                        // Use block scope to avoid "crosses initialization" error
                        imu_msg.header.stamp = this->get_clock()->now();
                        imu_msg.orientation.x = sensorValue.un.rotationVector.i;
                        imu_msg.orientation.y = sensorValue.un.rotationVector.j;
                        imu_msg.orientation.z = sensorValue.un.rotationVector.k;
                        imu_msg.orientation.w = sensorValue.un.rotationVector.real;
                        imu_msg.orientation_covariance[0] = sensorValue.un.rotationVector.accuracy;
                        
                        // Update diagnostic info
                        imu_msg_count_++;
                        is_connected_ = true;
                        // Estimate calibration from accuracy (0-3 scale)
                        float accuracy = sensorValue.un.rotationVector.accuracy;
                        if (accuracy < 0.1) calibration_status_ = 3;  // Excellent
                        else if (accuracy < 0.2) calibration_status_ = 2;  // Good
                        else if (accuracy < 0.5) calibration_status_ = 1;  // Fair
                        else calibration_status_ = 0;  // Poor
                        
                        imu_pub->publish(imu_msg);
                        break;
                    }
 
                    default:
                        break;
                }
                rclcpp::sleep_for(std::chrono::milliseconds(4)); // 250Hz = 4ms
            }
        }

    private:
        // Diagnostic functions
        void checkConnection(diagnostic_updater::DiagnosticStatusWrapper &stat) {
            if (is_connected_) {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "IMU connected");
                stat.add("Port", serial_port);
                stat.add("Messages received", imu_msg_count_);
            } else {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "IMU_TIMEOUT");
                stat.add("Error", "IMU not responding");
            }
        }
        
        void checkCalibration(diagnostic_updater::DiagnosticStatusWrapper &stat) {
            // BNO08X calibration status from accuracy field
            if (calibration_status_ >= 2) {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Well calibrated");
                stat.add("Calibration level", calibration_status_);
            } else if (calibration_status_ >= 1) {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "IMU_UNCALIBRATED");
                stat.add("Calibration level", calibration_status_);
                stat.add("Recommendation", "Move IMU in figure-8 pattern");
            } else {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "IMU_UNCALIBRATED");
                stat.add("Calibration level", calibration_status_);
                stat.add("Action required", "Calibration needed");
            }
        }
        
        void checkDataRate(diagnostic_updater::DiagnosticStatusWrapper &stat) {
            auto current_time = this->get_clock()->now();
            double elapsed = (current_time - last_imu_time_).seconds();
            
            if (elapsed > 1.0) {
                double rate = imu_msg_count_ / elapsed;
                
                if (rate >= 40.0) {  // Target is 50Hz, min acceptable 40Hz
                    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Data rate normal");
                    stat.add("Rate (Hz)", rate);
                } else if (rate >= 20.0) {
                    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Low data rate");
                    stat.add("Rate (Hz)", rate);
                } else {
                    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "IMU_TIMEOUT");
                    stat.add("Rate (Hz)", rate);
                }
                
                // Reset counters
                last_imu_time_ = current_time;
                imu_msg_count_ = 0;
            } else {
                stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Measuring...");
            }
        }
    
        BNO08X  bno08x;
        sh2_SensorValue_t sensorValue;
        sensor_msgs::msg::Imu imu_msg;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
        std::string serial_port;
        
        // Diagnostic members
        std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater_;
        rclcpp::TimerBase::SharedPtr diagnostic_timer_;
        rclcpp::Time last_imu_time_;
        int imu_msg_count_;
        bool is_connected_;
        int calibration_status_;
};

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Bno08xNode>();
    node->run();    // run is a self-defined function, containing the main loop for reading sensor data and publishing it
    rclcpp::shutdown();
    return 0;
}