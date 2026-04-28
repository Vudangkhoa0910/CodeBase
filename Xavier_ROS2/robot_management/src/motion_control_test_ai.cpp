#include <rclcpp/rclcpp.hpp>
#include<thread>
#include<iostream>
#include<algorithm>
#include<vector>
#include <cargobot_msgs/msg/motioncontrol.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cargobot_msgs/msg/apcontrol.hpp>
#include <cargobot_msgs/msg/lanefollowing.hpp>
#include <cargobot_msgs/msg/joystickcontrol.hpp>
#include <cargobot_msgs/msg/safety.hpp>
#define PUBLISH_RATE 30
#define SPEED_UP_ACCELERATION 1.0  

#define SPEED_DOWN_ACCELERATION_1 6.0 // m/(s^2) in tele-ope mode                                  # m/(s^2)
#define SPEED_DOWN_ACCELERATION_2 3.0 // m/(s^2) in AI drive mode
#define SPEED_DOWN_ACCELERATION_3 10.0 // m/(s^2) in EME

#define THRESHOLD_LIMIT_MAX_H  4.0f // m
#define THRESHOLD_LIMIT_MIN_H 0.3f  

#define THRESHOLD_LIMIT_EME  0.5f

#define THRESHOLD_LIMIT_MAX_V  1.0f // m
#define THRESHOLD_LIMIT_MIN_V  0.3f 
#define SPEED_MAX 3.0f

#define MAX_LINEAR_VEL 1.2f
#define MAX_ANGULAR_VEL 0.8f

template<class T>
T clip(T value, T min, T max)
{
    if ( value < min ) return min;
    if ( value > max ) return max;
    return  value ;
}
template<class T>
T sign(T value)
{
    if ( value < 0 ) return -1;
    if ( value > 0 ) return 1;
    return  value ;
}

// Defining the binary function
bool comp(int a, int b)
{
 return (a < b);
}


class MotionControl
{
    public:
    ros::NodeHandle nh;
    ros::Subscriber ap_control_sub,lane_following_sub, joy_stick_sub,motion_sub,odom_sub,safety_sub;
    ros::Publisher cmd_vel_pub;
    cargobot_msgs::msg::ApControl ap_msg;
    cargobot_msgs::msg::LaneFollowing ai_msg;
    cargobot_msgs::msg::JoystickControl joy_msg;
    cargobot_msgs::msg::MotionControl motion_msg;
    nav_msgs::msg::Odometry odom_msg;
    geometry_msgs::msg::Twist cmd_vel;
    bool stuck_flag = false;
    float speed_up_velocity_step,speed_up_as_equal,speed_down_velocity_step,speed_down_as_equal;
    float distance_front, distance_back, distance_left, distance_right;
    float threshold_linear_vel = 1.0f;
    MotionControl()
    {
        ap_control_sub = nh.subscribe<cargobot_msgs::msg::ApControl>("/ap_control",1,&MotionControl::apCallback,this,ros::TransportHints().tcpNoDelay());
        lane_following_sub = nh.subscribe<cargobot_msgs::msg::LaneFollowing>("/lane_follow_cmd",1,&MotionControl::aiCallback,this,ros::TransportHints().tcpNoDelay());
        joy_stick_sub = nh.subscribe<cargobot_msgs::msg::JoystickControl>("/joystick_control",1,&MotionControl::joyCallback,this,ros::TransportHints().tcpNoDelay());
        motion_sub = nh.subscribe<cargobot_msgs::msg::MotionControl>("/motion_control",1,&MotionControl::motionCallback,this,ros::TransportHints().tcpNoDelay());
        odom_sub = nh.subscribe<nav_msgs::msg::Odometry>("/odom",1,&MotionControl::odomCallback,this,ros::TransportHints().tcpNoDelay());
        safety_sub = nh.subscribe<cargobot_msgs::msg::Safety>("/safety_limit_speed",1,&MotionControl::safetyCallback,this,ros::TransportHints().tcpNoDelay());
        cmd_vel_pub = nh.advertise<geometry_msgs::msg::Twist>("/cmd_vel",1);
        std::string node_name = ros::this_node::getName();
        if (nh.getParam(node_name + "/" + "threshold", threshold_linear_vel))  RCLCPP_INFO(this->get_logger(),("Threshold limit vel: %f",threshold_linear_vel); 
    }
    void apCallback(cargobot_msgs::msg::ApControl msg)
    {
        ap_msg = msg;
    }
    void aiCallback(cargobot_msgs::msg::LaneFollowing msg)
    {
        ai_msg = msg;
    }
    void joyCallback(cargobot_msgs::msg::JoystickControl msg)
    {
        joy_msg = msg;
    }
    void motionCallback(cargobot_msgs::msg::MotionControl msg)
    {
        motion_msg = msg;
    }
    void odomCallback(nav_msgs::msg::Odometry msg)
    {
        odom_msg = msg;
    }
    void safetyCallback(cargobot_msgs::msg::Safety msg)
    {
        if(msg.data_sensor[1]*sin(M_PI*7/36)< THRESHOLD_LIMIT_MIN_V || msg.data_sensor[4]*sin(M_PI*7/36)<THRESHOLD_LIMIT_MIN_V)
        {
            distance_front = std::min<float>({msg.data_sensor[2],msg.data_sensor[3],msg.data_sensor[1]*(float)cos(M_PI*7/36),msg.data_sensor[4]*(float)cos(M_PI*7/36)});
        }  
        else
        {
            distance_front = std::min<float>(msg.data_sensor[2],msg.data_sensor[3]);
        }
        distance_back = msg.data_sensor[6];
        distance_left = std::min(msg.data_sensor[0],msg.data_sensor[1]*(float)sin(M_PI*7/36));
        distance_right = std::min(msg.data_sensor[5],msg.data_sensor[4]*(float)sin(M_PI*7/36));
    }
    float generateVelocity(float current_velocity, float desire_velocity)
    {
        float _set_velocity;        
        float delta_vel = desire_velocity - current_velocity;
        if(delta_vel * current_velocity >= 0)
        {
            int a = (int) (delta_vel/speed_up_velocity_step);
            if(a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_up_velocity_step * sign(delta_vel);
        }
        else
        {
            int a = (int) (delta_vel/speed_down_velocity_step);
            if(a == 0) _set_velocity = desire_velocity;
            else _set_velocity = current_velocity + speed_down_velocity_step * sign(delta_vel);
        }
        return _set_velocity;
    }
    void cal_speed_up_and_down()
    {
        if(motion_msg.mode == motion_msg.AP)
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_2 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        else
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_1 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
        if (distance_front < THRESHOLD_LIMIT_EME || distance_back < THRESHOLD_LIMIT_EME)
        {
            speed_down_velocity_step = SPEED_DOWN_ACCELERATION_3 / PUBLISH_RATE;
            speed_up_velocity_step = SPEED_UP_ACCELERATION / PUBLISH_RATE;
        }
    }
    geometry_msgs::msg::Twist safety_control(geometry_msgs::Twist vel)
    {
        float v_limit_front = 100.0;

        if(distance_front < threshold_linear_vel)
        {
            v_limit_front = 0;
        }
        float v_limit_back = 0;
        
        if (v_limit_back > v_limit_front)
        {
            v_limit_front = 0;
            v_limit_back = 0;
        }
        vel.linear.x = clip(vel.linear.x,(double)v_limit_back,(double)v_limit_front);
        return vel;
    }
    void motion(void)
    {
        double time_stuck = this->now().toSec() ;
        while(rclcpp::ok())
        {
            cmd_vel = geometry_msgs::msg::Twist();
            if (motion_msg.motion == motion_msg.MOVING)
            {
                switch (motion_msg.mode)
                {
                case motion_msg.AP:
                    // cmd_vel = ap_msg.ap_vel_cmd;
                    break;
                case motion_msg.AI:
                    cmd_vel = ai_msg.lane_follow_vel;
                    break;
                case motion_msg.JOY:
                    // cmd_vel = joy_msg.joystick_vel_cmd;
                    break;
                default:
                    break;
                }
            }
            double vel_linear_cmd = cmd_vel.linear.x;
            auto vel_cmd_limit = safety_control(cmd_vel);
            // cal_speed_up_and_down();
            // vel_cmd_limit.linear.x = generateVelocity(odom_msg.twist.twist.linear.x, vel_cmd_limit.linear.x);
            cmd_vel_pub.publish(vel_cmd_limit);
            ros::Rate(PUBLISH_RATE).sleep();
        }
    }

};

int main(int argc, char **argv)
  {
    ros::init(argc, argv, "motion_control");

    MotionControl motion_control;

    std::thread timer_thread(&MotionControl::motion, &motion_control);
    ros::spin();
    RCLCPP_INFO(this->get_logger(),("ahihi");
    timer_thread.join();
    // operation_mode_manager.manageOperationMode();
    ros::shutdown();
    return 0;
  }
