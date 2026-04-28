#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <cargobot_msgs/msg/route_planning_new.hpp>
#include <cargobot_msgs/msg/cruise_state.hpp>
#include <cargobot_msgs/msg/operation_state.hpp>
#include <cargobot_msgs/msg/server_command.hpp>
#include <std_msgs/msg/bool.hpp>
#include <robot_management/robot_const.h>

// Use message constants to avoid conflicts
using CruiseState = cargobot_msgs::msg::CruiseState;
using OperationState = cargobot_msgs::msg::OperationState;

// #define WAITING     1
// #define RECEIVED    2
// #define ROUTE_AVAILABLE   3
// #define ROUTE_UNAVAILABLE 101
// #define CHECK_POINT_COMING      4
// #define CHECK_POINT_ARRIVED     5

// #define DEACTIVATE 0
// #define CRUISE     1
// #define DEVELOPER  2
// #define DELIVERY   3

class CruiseStateManager : public rclcpp::Node
{
public:
    //sub
    rclcpp::Subscription<cargobot_msgs::msg::ServerCommand>::SharedPtr server_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::RoutePlanningNew>::SharedPtr route_planner_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::OperationState>::SharedPtr operation_mode_subscriber;
    //pub
    rclcpp::Publisher<cargobot_msgs::msg::CruiseState>::SharedPtr cruise_state_publisher;
    // msg
    cargobot_msgs::msg::ServerCommand server_msg;
    cargobot_msgs::msg::RoutePlanningNew route_planner_msg;
    cargobot_msgs::msg::CruiseState cruise_state_msg;
    cargobot_msgs::msg::OperationState operation_mode_msg;
    int cruise_state = CruiseState::WAITING;
    bool server_callback_flag = false;

    CruiseStateManager() : Node("cruise_state_manager")
    {
        server_subscriber = this->create_subscription<cargobot_msgs::msg::ServerCommand>(
            "/server_cmd", 10, std::bind(&CruiseStateManager::serverCmdCallback, this, std::placeholders::_1));
        route_planner_subscriber = this->create_subscription<cargobot_msgs::msg::RoutePlanningNew>(
            "/route_planner", 10, std::bind(&CruiseStateManager::routePlannerCallback, this, std::placeholders::_1));
        operation_mode_subscriber = this->create_subscription<cargobot_msgs::msg::OperationState>(
            "/operation_state", 10, std::bind(&CruiseStateManager::operationStateCallback, this, std::placeholders::_1));
        //Publisher
        cruise_state_publisher = this->create_publisher<cargobot_msgs::msg::CruiseState>("/cruise_state", 10);
    }

    void operationStateCallback(const cargobot_msgs::msg::OperationState::SharedPtr msg)
    {
        operation_mode_msg = *msg;
    }

    void serverCmdCallback(const cargobot_msgs::msg::ServerCommand::SharedPtr msg)
    {
        server_callback_flag = true;
        server_msg = *msg;
    }

    void routePlannerCallback(const cargobot_msgs::msg::RoutePlanningNew::SharedPtr msg)
    {
        if (operation_mode_msg.operation_mode_state == OperationState::CRUISE) route_planner_msg = *msg;
        else route_planner_msg = cargobot_msgs::msg::RoutePlanningNew();
    }

    void Waiting()
    {
        if (cruise_state != CruiseState::WAITING)
            RCLCPP_INFO(this->get_logger(), "In Waiting.");
        cruise_state = CruiseState::WAITING;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void Received()
    {
        if (cruise_state != CruiseState::RECEIVED)
            RCLCPP_INFO(this->get_logger(), "In Received.");
        cruise_state = CruiseState::RECEIVED;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void routeAvailable()
    {
        if (cruise_state != CruiseState::ROUTE_AVAILABLE)
            RCLCPP_INFO(this->get_logger(), "In Route Available.");
        cruise_state = CruiseState::ROUTE_AVAILABLE;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void routeUnavailable()
    {
        if (cruise_state != CruiseState::ROUTE_UNAVAILABLE)
            RCLCPP_INFO(this->get_logger(), "In Route Unavailable.");
        cruise_state = CruiseState::ROUTE_UNAVAILABLE;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void checkPointComing()
    {
        if (cruise_state != CruiseState::CHECK_POINT_COMING)
            RCLCPP_INFO(this->get_logger(), "In Check Point Coming.");
        cruise_state = CruiseState::CHECK_POINT_COMING;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void checkPointArrived()
    {
        if (cruise_state != CruiseState::CHECK_POINT_ARRIVED)
            RCLCPP_INFO(this->get_logger(), "In Check Point Arrived.");
        cruise_state = CruiseState::CHECK_POINT_ARRIVED;
        cruise_state_msg.cruise_state_monitor = cruise_state;
        cruise_state_publisher->publish(cruise_state_msg);
    }

    void run(int state)
    {
        switch (state)
        {
        case CruiseState::WAITING :
            Waiting();
            break;
        case CruiseState::RECEIVED:
            Received();
            break;
        case CruiseState::ROUTE_AVAILABLE :
            routeAvailable();
            break;
        case CruiseState::ROUTE_UNAVAILABLE :
            routeUnavailable();
            break;
        case CruiseState::CHECK_POINT_COMING :
            checkPointComing();
            break;
        case CruiseState::CHECK_POINT_ARRIVED :
            checkPointArrived();
            break;
        default:
            break;
        }
    }

    int checkNewState()
    {
        int new_cruise_state = cruise_state;
        int server_cmd_state = server_msg.server_cmd_state;
        int operation_mode_cmd = server_msg.operation_mode;
        int route_check = route_planner_msg.route_check;
        int destination = route_planner_msg.destination;
        int moving_state = route_planner_msg.moving_state;
        if (operation_mode_cmd == 2)
        {
            switch (cruise_state)
            {
            case CruiseState::WAITING :
                if (server_cmd_state == 2) new_cruise_state = CruiseState::RECEIVED;
                break;
            case CruiseState::RECEIVED:
                if (route_check == 1) new_cruise_state = CruiseState::ROUTE_UNAVAILABLE;
                if (route_check == 2) new_cruise_state = CruiseState::ROUTE_AVAILABLE;
                break;
            case CruiseState::ROUTE_AVAILABLE :
                if (destination ==1 && moving_state == 1) new_cruise_state = CruiseState::CHECK_POINT_COMING;
                break;
            case CruiseState::ROUTE_UNAVAILABLE :
                if (route_check == 2) new_cruise_state = CruiseState::ROUTE_AVAILABLE;
                break;
            case CruiseState::CHECK_POINT_COMING :
                if (destination == 1 && moving_state == 2) new_cruise_state = CruiseState::CHECK_POINT_ARRIVED;
                break;
            case CruiseState::CHECK_POINT_ARRIVED :
                new_cruise_state = CruiseState::WAITING;
                server_msg.server_cmd_state = 0;
                break;
            default:
                break;
            }
            if (server_callback_flag && server_cmd_state == 1) 
            {
                new_cruise_state = CruiseState::WAITING;
                server_callback_flag = false;
            }
        }
        else if (operation_mode_cmd == 1)
        {
            new_cruise_state = CruiseState::WAITING;
            server_callback_flag = false;
        }
        return new_cruise_state;
    }

    void manageCruiseStateOnce()
    {
        int state = checkNewState();
        run(state);
    }

    void setupTimer()
    {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(1000), std::bind(&CruiseStateManager::manageCruiseStateOnce, this)); // 1 Hz
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto cruise_state_manager = std::make_shared<CruiseStateManager>();
    cruise_state_manager->setupTimer();
    rclcpp::spin(cruise_state_manager);
    rclcpp::shutdown();
    return 0;
}