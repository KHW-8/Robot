#ifndef BUS_SERVO_H
#define BUS_SERVO_H

///////////////* Headers *///////////////

/* Core */
//// Hardware
/// Interfaces
#include "peripheral_msgs/msg/bus_servo.hpp"
#include "peripheral_msgs/srv/bus_servo_request.hpp"
#include "board_msgs/srv/packet.hpp"

/* ROS2 */
#include <cstdint>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vector>

/////////////////////////////////////////

////////////////////* Enumeration *////////////////////


///////////////////////////////////////////////////////

////////////////////* Classes *////////////////////

class BusServo : public rclcpp::Node {
public:
    BusServo();
    
public:
    auto read_pos(const std::vector<peripheral_msgs::msg::BusServo::_id_type>& servo_ids) -> std::vector<peripheral_msgs::msg::BusServo>;
    auto set_pos(const std::vector<peripheral_msgs::msg::BusServo>& servos) -> void;

private:
    // Callback
    auto initialization_complete([[maybe_unused]]const std_srvs::srv::Trigger::Request::SharedPtr& request, const std_srvs::srv::Trigger::Response::SharedPtr& response) -> void;
    auto handle_request(const peripheral_msgs::srv::BusServoRequest::Request::SharedPtr& request, const peripheral_msgs::srv::BusServoRequest::Response::SharedPtr& response) -> void;
    
    // Handle
    auto handle_packet(const std::vector<uint8_t>& packet) -> std::vector<peripheral_msgs::msg::BusServo>;

    // Initialization
    auto initialize() -> void;
    auto initialize_board_controller_module() -> void;

private:
    // Callback group
    rclcpp::CallbackGroup::SharedPtr cli_board_controller_cb_group;

    // Client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_board_controller_ready;
    rclcpp::Client<board_msgs::srv::Packet>::SharedPtr cli_board_controller;

    // Service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_ini;
    rclcpp::Service<peripheral_msgs::srv::BusServoRequest>::SharedPtr srv_request;

    std::map<uint8_t, uint8_t> servo_angles;
};

/////////////////////////////////////////////////////

#endif