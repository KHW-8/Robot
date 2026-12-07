#ifndef KINEMATICS_CALCULATOR_H
#define KINEMATICS_CALCULATOR_H

//////////* Headers *//////////

/* Core */
#include "inverse_kinematics.h"
#include "kinematics_msgs/srv/pose.hpp"
#include "kinematics_msgs/srv/angles.hpp"
#include "peripheral_msgs/msg/bus_servo.hpp"
#include "peripheral_msgs/srv/bus_servo_request.hpp"

/* ROS */
#include <memory>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/service.hpp>
#include "std_srvs/srv/trigger.hpp"

/* STD */
#include <cstdint>
#include <utility>
#include <vector>

/* SymEngine */
#include <symengine/matrix.h>


///////////////////////////////

//////////* Enumeration *//////////

enum class KinematicsType {
    NONE,
    FORWARD,
    INVERSE
};

///////////////////////////////////

//////////* Classes *//////////

struct ServoAngleRelation {
    uint8_t servo_id;
    std::pair<double, double> servo_angle_interval;

    uint8_t theta_id;
    std::pair<double, double> theta_interval;
};

class KinematicsCalculator : public rclcpp::Node {
public:
    KinematicsCalculator();

private:
    // Calculate
    auto test(KinematicsType type) -> void;

    // Callback
    auto calculate_pose(std::shared_ptr<kinematics_msgs::srv::Pose::Request> request, std::shared_ptr<kinematics_msgs::srv::Pose::Response> response) -> void;
    auto calculate_angles(std::shared_ptr<kinematics_msgs::srv::Angles::Request> request, std::shared_ptr<kinematics_msgs::srv::Angles::Response> response) -> void;

    auto initialization_complete([[maybe_unused]]std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response) -> void;

    // Convert
    auto servo_angle_to_theta(uint8_t servo_id, uint8_t angle) -> std::pair<bool, double>;
    auto theta_to_servo_angle(uint8_t theta_id, double angle) -> std::pair<bool, double>;
    auto theta_id_to_servo_id(uint8_t theta_id) -> std::pair<bool, uint8_t>;

    // Generate
    auto generate_kinematics_equations() -> void;
    
    // Initialization
    auto initialize() -> void;
    auto initialize_servo_modlue() -> void;
    auto initialize_servo_angle_relation_map() -> void;

    // Read
    auto read_bus_servo_angles() -> std::vector<peripheral_msgs::msg::BusServo>;

    // Print
    auto print_solutions(const std::vector<Solution>& solutions) -> void;

private:
    // Callback group
    rclcpp::CallbackGroup::SharedPtr srv_pose_cb_group;

    // Client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli_robot_controller;
    rclcpp::Client<peripheral_msgs::srv::BusServoRequest>::SharedPtr cli_servo;

    // Service
    rclcpp::Service<kinematics_msgs::srv::Pose>::SharedPtr srv_pose;
    rclcpp::Service<kinematics_msgs::srv::Angles>::SharedPtr srv_angles;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_ini;

    // Kinematics
    SymEngine::DenseMatrix wrist_kinematics_equation;
    SymEngine::DenseMatrix end_effector_kinematics_equation;

    std::map<uint8_t, ServoAngleRelation> servo_angle_relation_map;
    std::map<uint8_t, std::pair<double, double> > theta_interval_map;
};

///////////////////////////////

#endif
