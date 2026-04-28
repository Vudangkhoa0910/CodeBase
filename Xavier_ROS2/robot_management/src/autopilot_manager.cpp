#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <cargobot_msgs/msg/route_planning_new.hpp>
#include <cargobot_msgs/msg/lane_following.hpp>
#include <cargobot_msgs/msg/ap_control.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>

#define PI 3.1416f
#define K_P 0.3
#define A -20.8
#define B 22.5
#define C -7.17
#define D 1.51
#define LF_MAX_VELOCITY_X 1.2
#define ANGULAR_VEL 0.15

template<class T>
T clip(T value, T min, T max)
{
    if ( value < min ) return min;
    if ( value > max ) return max;
    return  value ;
}

double velocityFromAngular (double angular)
{
    return A * pow(angular,3) + B * pow(angular,2) + C * angular + D;
}

class AutopilotManager : public rclcpp::Node
{
public:
    rclcpp::Subscription<cargobot_msgs::msg::RoutePlanningNew>::SharedPtr route_planner_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::LaneFollowing>::SharedPtr lane_follow_subscriber;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber;

    rclcpp::Publisher<cargobot_msgs::msg::ApControl>::SharedPtr autopilot_publisher;

    cargobot_msgs::msg::RoutePlanningNew route_planner_msg;
    cargobot_msgs::msg::LaneFollowing lane_follow_msg;
    nav_msgs::msg::Odometry odom_msg;
    cargobot_msgs::msg::ApControl ap_control_msg; 

    AutopilotManager() : Node("autopilot_manager")
    {
        RCLCPP_INFO(this->get_logger(), "Autopilot Manager");
        route_planner_subscriber = this->create_subscription<cargobot_msgs::msg::RoutePlanningNew>("/route_planner", 10, std::bind(&AutopilotManager::routePlannerCallback, this, std::placeholders::_1));
        lane_follow_subscriber = this->create_subscription<cargobot_msgs::msg::LaneFollowing>("/lane_follow_cmd", 10, std::bind(&AutopilotManager::laneFollowCallback, this, std::placeholders::_1));
        odom_subscriber = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&AutopilotManager::odomCallback, this, std::placeholders::_1));
        autopilot_publisher = this->create_publisher<cargobot_msgs::msg::ApControl>("/ap_control", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&AutopilotManager::autopilotManager, this));  // 20Hz — relays cached lane_follow/route_planner msgs
    }

    void routePlannerCallback(const cargobot_msgs::msg::RoutePlanningNew::SharedPtr msg)
    {
        route_planner_msg = *msg;
    }
    void laneFollowCallback(const cargobot_msgs::msg::LaneFollowing::SharedPtr msg)
    {
        lane_follow_msg = *msg;
    }
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_msg = *msg;
    }
    void ap_control()
    {
        ap_control_msg.ap_ready = lane_follow_msg.lane_follow_ready;
        geometry_msgs::msg::Twist lane_follow_cmd = lane_follow_msg.lane_follow_vel;
        float a = clip(0.0f, route_planner_msg.angular_velocity_right, route_planner_msg.angular_velocity_left);
        a = clip(a, - PI/2, PI/2);
        auto w_limit_right = route_planner_msg.angular_velocity_right * K_P;
        auto w_limit_left = route_planner_msg.angular_velocity_left * K_P;
        ap_control_msg.ap_vel_cmd.angular.z = clip(lane_follow_cmd.angular.z, (double) w_limit_right, (double) w_limit_left);
        auto _x = velocityFromAngular(ap_control_msg.ap_vel_cmd.angular.z);
        ap_control_msg.ap_vel_cmd.linear.x = clip(_x, 0.0, LF_MAX_VELOCITY_X) * cos(a);
        auto linear_x_feedback = odom_msg.twist.twist.linear.x;
        auto max_angular_z = ANGULAR_VEL * pow(2,linear_x_feedback);
        ap_control_msg.ap_vel_cmd.angular.z = clip(ap_control_msg.ap_vel_cmd.angular.z, - max_angular_z, max_angular_z);
        if ( route_planner_msg.service == 2)
        {
            ap_control_msg.ap_vel_cmd.linear.x = clip( ap_control_msg.ap_vel_cmd.linear.x , 0.0, 0.5);
        }
        autopilot_publisher->publish(ap_control_msg);
    }
        void ap_control_new()     // if service == 1 route_planning , or lane following
    {
        if ( route_planner_msg.service == 1 )
        {
            ap_control_msg.ap_ready = lane_follow_msg.lane_follow_ready;
            geometry_msgs::msg::Twist lane_follow_cmd = lane_follow_msg.lane_follow_vel;
            float a = clip(0.0f, route_planner_msg.angular_velocity_right, route_planner_msg.angular_velocity_left);
            a = clip(a, - PI/2, PI/2);
            auto w_limit_right = route_planner_msg.angular_velocity_right * K_P;
            auto w_limit_left = route_planner_msg.angular_velocity_left * K_P;
            ap_control_msg.ap_vel_cmd.angular.z = clip(lane_follow_cmd.angular.z, (double) w_limit_right, (double) w_limit_left);
            auto _x = velocityFromAngular(ap_control_msg.ap_vel_cmd.angular.z);
            ap_control_msg.ap_vel_cmd.linear.x = clip(_x, 0.0, LF_MAX_VELOCITY_X) * cos(a);
            auto linear_x_feedback = odom_msg.twist.twist.linear.x;
            auto max_angular_z = ANGULAR_VEL * pow(2,linear_x_feedback);
            ap_control_msg.ap_vel_cmd.angular.z = clip(ap_control_msg.ap_vel_cmd.angular.z, - max_angular_z, max_angular_z);
        }
        else
        {
            ap_control_msg.ap_ready = lane_follow_msg.lane_follow_ready;
            geometry_msgs::msg::Twist lane_follow_cmd = lane_follow_msg.lane_follow_vel;
            ap_control_msg.ap_vel_cmd = lane_follow_msg.lane_follow_vel;      
        }
        if ( route_planner_msg.service == 2)
        {
            ap_control_msg.ap_vel_cmd.linear.x = clip( ap_control_msg.ap_vel_cmd.linear.x , 0.0, 0.5);
        }
        // std::cout<<"vel: "<< ap_control_msg.ap_vel_cmd.linear.x<<std::endl;
        autopilot_publisher->publish(ap_control_msg);
    }
    void autopilotManager()
    {
        ap_control_new();
    }

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AutopilotManager>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

