#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <cargobot_msgs/msg/route_planning_new.hpp>
#include <cargobot_msgs/msg/delivery_state.hpp>
#include <cargobot_msgs/msg/operation_state.hpp>
#include <cargobot_msgs/msg/server_command.hpp>
#include <std_msgs/msg/bool.hpp>
#include <robot_management/robot_const.h>

// Use message constants to avoid conflicts
using DeliveryState = cargobot_msgs::msg::DeliveryState;
using OperationState = cargobot_msgs::msg::OperationState;

// #define ORDER_WAITING     1
// #define ORDER_RECEIVED    2
// #define ROUTE_AVAILABLE   3
// #define ROUTE_UNAVAILABLE 101
// #define STORE_COMING      4
// #define STORE_ARRIVED     5
// #define PACKAGE_SENT      6
// #define CUSTOMER_COMING   7
// #define CUSTOMER_ARRIVED  8
// #define CUSTOMER_ENCOUNTERED 9
// #define CUSTOMER_NOT_ENCOUNTER 102
// #define PACKAGE_DELIVERED  10

// #define DEACTIVATE 0
// #define CRUISE     1
// #define DEVELOPER  2
// #define DELIVERY   3

class DeliveryStateManager : public rclcpp::Node {
public:
public:
    //sub
    rclcpp::Subscription<cargobot_msgs::msg::ServerCommand>::SharedPtr server_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::RoutePlanningNew>::SharedPtr route_planner_subscriber;
    rclcpp::Subscription<cargobot_msgs::msg::OperationState>::SharedPtr operation_mode_subscriber;
    //pub
    rclcpp::Publisher<cargobot_msgs::msg::DeliveryState>::SharedPtr delivery_state_publisher;
    // msg
    cargobot_msgs::msg::ServerCommand server_msg;
    cargobot_msgs::msg::RoutePlanningNew route_planner_msg;
    cargobot_msgs::msg::DeliveryState delivery_state_msg;
    cargobot_msgs::msg::OperationState operation_mode_msg;
    //
    bool customer_encounter = true;
    bool server_callback_flag = false;
    int delivery_state = 1;
    double timer;
    int resume_state = 0;

    DeliveryStateManager() : Node("delivery_state_manager")
    {
        //Subscriber
        server_subscriber = this->create_subscription<cargobot_msgs::msg::ServerCommand>(
            "/server_cmd", 10, std::bind(&DeliveryStateManager::serverCmdCallback, this, std::placeholders::_1));
        route_planner_subscriber = this->create_subscription<cargobot_msgs::msg::RoutePlanningNew>(
            "/route_planner", 10, std::bind(&DeliveryStateManager::routePlannerCallback, this, std::placeholders::_1));
        operation_mode_subscriber = this->create_subscription<cargobot_msgs::msg::OperationState>(
            "/operation_state", 10, std::bind(&DeliveryStateManager::operationStateCallback, this, std::placeholders::_1));
        //Publisher
        delivery_state_publisher = this->create_publisher<cargobot_msgs::msg::DeliveryState>("/delivery_state", 10);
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
        if (operation_mode_msg.operation_mode_state == OperationState::DELIVERY) route_planner_msg = *msg;
        else route_planner_msg = cargobot_msgs::msg::RoutePlanningNew();
    }
    
    void orderWaiting()
    {
        if (delivery_state != DeliveryState::ORDER_WAITING)
            RCLCPP_INFO(this->get_logger(), "In Order Waiting.");
        delivery_state = DeliveryState::ORDER_WAITING;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void orderReceived()
    {
        if (delivery_state != DeliveryState::ORDER_RECEIVED)
            RCLCPP_INFO(this->get_logger(), "In Order Received.");
        delivery_state = DeliveryState::ORDER_RECEIVED;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void routeAvailable()
    {
        if (delivery_state != DeliveryState::ROUTE_AVAILABLE)
            RCLCPP_INFO(this->get_logger(), "In Route Available.");
        delivery_state = DeliveryState::ROUTE_AVAILABLE;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void routeUnavailable()
    {
        if (delivery_state != DeliveryState::ROUTE_UNAVAILABLE)
            RCLCPP_INFO(this->get_logger(), "In Route Unavailable.");
        delivery_state = DeliveryState::ROUTE_UNAVAILABLE;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void storeComing()
    {
        if (delivery_state != DeliveryState::STORE_COMING)
            RCLCPP_INFO(this->get_logger(), "In Store Coming.");
        delivery_state = DeliveryState::STORE_COMING;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void storeArrived()
    {
        if (delivery_state != DeliveryState::STORE_ARRIVED)
            RCLCPP_INFO(this->get_logger(), "In Store Arrived.");
        delivery_state = DeliveryState::STORE_ARRIVED;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void packageSent()
    {
        if (delivery_state != DeliveryState::PACKAGE_SENT)
            RCLCPP_INFO(this->get_logger(), "In Package Sent.");
        delivery_state = DeliveryState::PACKAGE_SENT;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void customerComing()
    {
        if (delivery_state != DeliveryState::CUSTOMER_COMING)
            RCLCPP_INFO(this->get_logger(), "In Customer Coming.");
        delivery_state = DeliveryState::CUSTOMER_COMING;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void customerArrived()
    {
        if (delivery_state != DeliveryState::CUSTOMER_ARRIVED)
            RCLCPP_INFO(this->get_logger(), "In Customer Arrived.");
        delivery_state = DeliveryState::CUSTOMER_ARRIVED;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
        customer_encounter = true;
        if(this->now().seconds() - timer > 10*60)
        {
            customer_encounter = false;
        }
    }
    void customerEncountered()
    {
        if (delivery_state != DeliveryState::CUSTOMER_ENCOUNTERED)
            RCLCPP_INFO(this->get_logger(), "In Customer Encountered.");
        delivery_state = DeliveryState::CUSTOMER_ENCOUNTERED;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void customerNotEncounter()
    {
        if (delivery_state != DeliveryState::CUSTOMER_NOT_ENCOUNTER)
            RCLCPP_INFO(this->get_logger(), "In Customer Not Encounter.");
        delivery_state = DeliveryState::CUSTOMER_NOT_ENCOUNTER;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void packageDelivered()
    {
        if (delivery_state != DeliveryState::PACKAGE_DELIVERED)
            RCLCPP_INFO(this->get_logger(), "In Package Delivered.");
        delivery_state = DeliveryState::PACKAGE_DELIVERED;
        delivery_state_msg.delivery_state_monitor = delivery_state;
        delivery_state_publisher->publish(delivery_state_msg);
    }
    void run(int state)
    {
        if (state != delivery_state) timer = this->now().seconds();
        switch (state)
        {
        case DeliveryState::ORDER_WAITING :
            orderWaiting();
            break;
        case DeliveryState::ORDER_RECEIVED:
            orderReceived();
            break;
        case DeliveryState::ROUTE_AVAILABLE :
            routeAvailable();
            break;
        case DeliveryState::ROUTE_UNAVAILABLE :
            routeUnavailable();
            break;
        case DeliveryState::STORE_COMING :
            storeComing();
            break;
        case DeliveryState::STORE_ARRIVED :
            storeArrived();
            break;
        case DeliveryState::PACKAGE_SENT :
            packageSent();
            break;
        case DeliveryState::CUSTOMER_COMING :
            customerComing();
            break;
        case DeliveryState::CUSTOMER_ARRIVED :
            customerArrived();
            break;
        case DeliveryState::CUSTOMER_ENCOUNTERED :
            customerEncountered();
            break;
        case DeliveryState::CUSTOMER_NOT_ENCOUNTER :
            customerNotEncounter();
            break;
        case DeliveryState::PACKAGE_DELIVERED :
            packageDelivered();
            break;
        default:
            break;
        }
    }
    int checkNewState()
    {
        int new_delivery_state = delivery_state;
        int server_cmd_state = 0;
        int operation_mode = server_msg.operation_mode;
        // int server_confirmation = server_msg.confirmation; // unused
        int route_check = route_planner_msg.route_check;
        int destination = route_planner_msg.destination;
        int moving_state = route_planner_msg.moving_state;
        // bool return_package = route_planner_msg.return_package; // unused
        if (server_callback_flag)
        {
            server_cmd_state = server_msg.server_cmd_state;
            server_callback_flag = false;
        }
        if (operation_mode == 1)
        {
            switch (delivery_state)
            {
            case DeliveryState::ORDER_WAITING :
                if (server_cmd_state >= 2) new_delivery_state = DeliveryState::ORDER_RECEIVED;
                if (server_cmd_state > 3) resume_state = server_cmd_state;
                break;
            case DeliveryState::ORDER_RECEIVED :
                if (route_check == 1) new_delivery_state = DeliveryState::ROUTE_UNAVAILABLE;
                if (route_check == 2) new_delivery_state = DeliveryState::ROUTE_AVAILABLE;
                if ((server_cmd_state >= DeliveryState::CUSTOMER_ARRIVED && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED)) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::ROUTE_AVAILABLE :
                if (destination == 1 && moving_state == 1) new_delivery_state = DeliveryState::STORE_COMING;
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state ) new_delivery_state = server_cmd_state;
                if (resume_state > 0 ) 
                { 
                    new_delivery_state = resume_state;
                    resume_state = 0;
                }
                break;
            case DeliveryState::ROUTE_UNAVAILABLE :
                if (route_check == 2) new_delivery_state = DeliveryState::ROUTE_AVAILABLE;
                break;
            case DeliveryState::STORE_COMING :
                if (destination == 1 && moving_state == 2) new_delivery_state = DeliveryState::STORE_ARRIVED;
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::STORE_ARRIVED :
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::PACKAGE_SENT :
                if (destination == 2 && moving_state == 1) new_delivery_state = DeliveryState::CUSTOMER_COMING;
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::CUSTOMER_COMING :
                if (destination == 2 && moving_state == 2) new_delivery_state = DeliveryState::CUSTOMER_ARRIVED;
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::CUSTOMER_ARRIVED :
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::CUSTOMER_ENCOUNTERED :
                if (server_cmd_state >= 2 && server_cmd_state <= DeliveryState::PACKAGE_DELIVERED && server_cmd_state != delivery_state && server_cmd_state != DeliveryState::ROUTE_AVAILABLE) new_delivery_state = server_cmd_state;
                break;
            case DeliveryState::PACKAGE_DELIVERED :
                new_delivery_state = DeliveryState::ORDER_WAITING;
                server_msg.server_cmd_state = 0;
                break;
            default:
                break;
            }
            if (server_cmd_state == 1) 
            {
                new_delivery_state = DeliveryState::ORDER_WAITING;
            }
        }
        else if (operation_mode == 2)
        {
            new_delivery_state = DeliveryState::ORDER_WAITING;
            server_callback_flag = false;
        }
        return new_delivery_state;
    }

    void manageDeliveryStateOnce()
    {
        int state = checkNewState();
        run(state);
    }
    void setupTimer()
    {
        timer_ = this->create_wall_timer(std::chrono::milliseconds(2000), std::bind(&DeliveryStateManager::manageDeliveryStateOnce, this)); // 0.5 Hz (every 2s)
    }
private:
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto delivery_state_manager = std::make_shared<DeliveryStateManager>();
    delivery_state_manager->setupTimer();
    rclcpp::spin(delivery_state_manager);
    rclcpp::shutdown();
    return 0;
}