#ifndef ROBOT_CONST_H
#define ROBOT_CONST_H

// Note: All state constants are now defined in the ROS2 message files:
// - Delivery states: cargobot_msgs::msg::DeliveryState::ORDER_WAITING, etc.
// - Operation modes: cargobot_msgs::msg::OperationState::DEACTIVATE, etc.
// - Drive modes: cargobot_msgs::msg::DriveState::RC_MODE, etc.

/* Cruise State Constants - these don't conflict with message definitions */
#define CRUISE_WAITING     11
#define CRUISE_RECEIVED    12
#define CRUISE_ROUTE_AVAILABLE   13
#define CRUISE_CHECK_POINT_COMING      14
#define CRUISE_CHECK_POINT_ARRIVED     15
#define CRUISE_ROUTE_UNAVAILABLE 111

#endif // ROBOT_CONST_H

