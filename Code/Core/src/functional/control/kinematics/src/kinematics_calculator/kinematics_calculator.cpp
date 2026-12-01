//////////* Headers *//////////
#include "kinematics_calculator.h"

/* Core */
//// Kinematics
#include "forward_kinematics.h"
#include "inverse_kinematics.h"
//// Interfaces
//// Global
#include "kinematics.h"
#include "kinematics_msgs/srv/pose.hpp"
#include "math.h"
#include "peripheral_msgs/msg/bus_servo.hpp"
#include "utility.hpp"

/* Eigen */
#include <eigen3/Eigen/src/Core/Matrix.h>

/* ROS */
#include <rclcpp/executors.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <std_srvs/srv/trigger.hpp>

/* STD */
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <functional>

/* SymEngine */
#include <symengine/basic.h>
#include <symengine/integer.h>
#include <symengine/matrix.h>
#include <symengine/real_double.h>
#include <symengine/symbol.h>

///////////////////////////////

//////////* Global Variables *//////////

auto alpha1 = deg_to_rad(-90);
auto alpha4 = deg_to_rad(90);

auto link1 = 0.095;
auto link2 = 0.1;
auto link3 = 0.1;
auto link4 = 0.055;
auto gripper_min_length = 0.09;
auto gripper_max_length = 0.115;

////////////////////////////////////////

//////////* Functions *//////////

KinematicsCalculator::KinematicsCalculator() 
    : Node("kinematics_calculator")
{
    initialize();
}

auto KinematicsCalculator::receive_pose(std::shared_ptr<kinematics_msgs::srv::Pose::Request> request, 
                                        std::shared_ptr<kinematics_msgs::srv::Pose::Response> response) -> void
{
    auto solutions = InverseKinematics::calculate(
        Eigen::Vector3d{
            request->pose.position.x,
            request->pose.position.y,
            request->pose.position.z,
        },
        request->pitch,
        this->theta_interval_map
    );

    if (solutions.empty()) {
        RCLCPP_INFO(rclcpp::get_logger(""), "No solutions.");

        response->success = false;
        return;
    }

    print_solutions(solutions);

    auto solution = solutions.begin();

    for (auto it = solution->theta_value_map.rbegin(); it != solution->theta_value_map.rend(); it++) {
        const auto& theta_id = it->first;
        const auto& theta = it->second;

        const auto& res1 = theta_id_to_servo_id(theta_id);
        const auto& res2 = theta_to_servo_angle(theta_id, theta);

        peripheral_msgs::msg::BusServo servo;
        servo.id = res1.first ? res1.second : 0;
        servo.angle = res2.first ? res2.second : 0;
        servo.duration = 2;

        response->servos.emplace_back(servo);
    }

    response->success = true;
}


auto KinematicsCalculator::initialization_complete([[maybe_unused]]std::shared_ptr<std_srvs::srv::Trigger::Request> request, 
                                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) -> void 
{
    response->success = true;
}


auto KinematicsCalculator::servo_angle_to_theta(uint8_t servo_id, uint8_t angle) -> std::pair<bool, double> {
    auto it = this->servo_angle_relation_map.find(servo_id);
    if (it == this->servo_angle_relation_map.end())
        return { false, 0};

    auto servo_angle_interval = it->second.servo_angle_interval;
    auto theta_interval = it->second.theta_interval;

    double offset = 0;

    // Compare left and right boundaries, then calculate offset
    if (servo_angle_interval.first < servo_angle_interval.second) {
        // Check whether the angle's value is within the range
        if (angle < servo_angle_interval.first || angle > servo_angle_interval.second)
            return { false, 0 };

        offset = angle - servo_angle_interval.first;
    } else {
        // Check whether the angle's value is within the range
        if (angle > servo_angle_interval.first || angle < servo_angle_interval.second)
            return { false, 0 };

        offset = servo_angle_interval.first - angle;
    }
    
    // Calculate theta value
    double theta = theta_interval.first + offset;

    if (theta < theta_interval.first || theta > theta_interval.second)
        return { false, 0 };

    return { true, theta };
}

auto KinematicsCalculator::theta_to_servo_angle(uint8_t theta_id, double angle) -> std::pair<bool, double> {
    auto it = std::find_if(
        this->servo_angle_relation_map.begin(),
        this->servo_angle_relation_map.end(),
        [=](std::pair<uint8_t, ServoAngleRelation> pair){
            return pair.second.theta_id == theta_id;
        }
    );

    if (it == this->servo_angle_relation_map.end())
        return { false, 0};

    auto servo_angle_interval = it->second.servo_angle_interval;
    auto theta_interval = it->second.theta_interval;

    // Check whether the angle's value is within the range
    if (angle < theta_interval.first || angle > theta_interval.second)
        return { false, 0 };

    const double& offset = angle - theta_interval.first;
    double servo_angle = 0;

    // Compare left and right boundaries, then calculate offset
    if (servo_angle_interval.first < servo_angle_interval.second) {
        servo_angle = servo_angle_interval.first + offset;

        if (servo_angle < servo_angle_interval.first || servo_angle > servo_angle_interval.second)
            return { false, 0 };
    } else {
        servo_angle = servo_angle_interval.first - offset;

        if (servo_angle > servo_angle_interval.first || servo_angle < servo_angle_interval.second)
            return { false, 0 };
    }

    return { true, servo_angle};
}

auto KinematicsCalculator::theta_id_to_servo_id(uint8_t theta_id) -> std::pair<bool, uint8_t> {
    auto it = std::find_if(
        this->servo_angle_relation_map.begin(),
        this->servo_angle_relation_map.end(),
        [=](std::pair<uint8_t, ServoAngleRelation> pair){
            return pair.second.theta_id == theta_id;
        }
    );

    if (it == this->servo_angle_relation_map.end())
        return { false, 0 };

    return { true, it->first };
}


auto KinematicsCalculator::calculate(KinematicsType type) -> void {
    switch (type) {
    case KinematicsType::FORWARD: {
        auto T = this->forward_kinematics_equation;

        const auto& theta1 = servo_angle_to_theta(6, 120).second;
        const auto& theta2 = servo_angle_to_theta(5, 140).second;
        const auto& theta3 = servo_angle_to_theta(4, 195).second;
        const auto& theta4 = servo_angle_to_theta(3, 30).second;
        // const auto& theta2 = servo_angle_to_theta(5, 80).second;
        // const auto& theta3 = servo_angle_to_theta(4, 180).second;
        // const auto& theta4 = servo_angle_to_theta(3, 40).second;
        const auto& theta5 = servo_angle_to_theta(2, 120).second;

        substitute(T, SymEngine::symbol("α1"), SymEngine::real_double(alpha1));
        substitute(T, SymEngine::symbol("α4"), SymEngine::real_double(alpha4));
        substitute(T, SymEngine::symbol("a2"), SymEngine::real_double(link2));
        substitute(T, SymEngine::symbol("a3"), SymEngine::real_double(link3));
        substitute(T, SymEngine::symbol("d1"), SymEngine::real_double(link1));
        substitute(T, SymEngine::symbol("d5"), SymEngine::real_double(link4));
        substitute(T, SymEngine::symbol("d6"), SymEngine::real_double(gripper_max_length));
        substitute(T, SymEngine::symbol("Θ1"), SymEngine::real_double(deg_to_rad(theta1)));
        substitute(T, SymEngine::symbol("Θ2"), SymEngine::real_double(deg_to_rad(theta2)));
        substitute(T, SymEngine::symbol("Θ3"), SymEngine::real_double(deg_to_rad(theta3)));
        substitute(T, SymEngine::symbol("Θ4"), SymEngine::real_double(deg_to_rad(theta4)));
        substitute(T, SymEngine::symbol("Θ5"), SymEngine::real_double(deg_to_rad(theta5)));

        RCLCPP_INFO(this->get_logger(), "%f, %f, %f, %f, %f", theta1, theta2, theta3, theta4, theta5);
        std::cout << T << std::endl;

        
        auto res = to_eigen_matrix(T);
        if (res.first) {
            auto rpy = rotation_matrix_to_rpy(res.second.topLeftCorner<3, 3>());
            std::cout << rpy << std::endl;
        }

        auto solutions = InverseKinematics::calculate(T, this->theta_interval_map);

        print_solutions(solutions);
        RCLCPP_INFO(rclcpp::get_logger(""), "===================");

    } break;
    case KinematicsType::INVERSE: {
        auto solutions = InverseKinematics::calculate(
            Eigen::Vector3d{ 0.14522118427601, 0, 0.107071058184567}, 
            145,
            this->theta_interval_map
        );

        print_solutions(solutions);
            
    } break;
    default: break;
    }
}


auto KinematicsCalculator::generate_forward_kinematics_equation() -> void {
    this->transformation_operators = ForwardKinematics::generate_transformation_operators({
        DHParameter(SymEngine::integer(0),          SymEngine::integer(0),          SymEngine::symbol("d1"),    SymEngine::symbol("Θ1")),
        DHParameter(SymEngine::symbol("α1"),     SymEngine::integer(0),          SymEngine::integer(0),         SymEngine::symbol("Θ2")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a2"),     SymEngine::integer(0),         SymEngine::symbol("Θ3")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a3"),     SymEngine::integer(0),         SymEngine::symbol("Θ4")),
        DHParameter(SymEngine::symbol("α4"),     SymEngine::integer(0),          SymEngine::symbol("d5"),    SymEngine::symbol("Θ5")),
        DHParameter(SymEngine::integer(0),          SymEngine::integer(0),          SymEngine::symbol("d6"),    SymEngine::integer(0)),
    });

    this->forward_kinematics_equation = ForwardKinematics::generate_equation(this->transformation_operators);
}


auto KinematicsCalculator::initialize() -> void {
    initialize_servo_angle_relation_map();

    generate_forward_kinematics_equation();

    this->srv_pose = this->create_service<kinematics_msgs::srv::Pose>(
        "~/pose", 
        std::bind(
            &KinematicsCalculator::receive_pose, 
            this, 
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    this->srv_ini = this->create_service<std_srvs::srv::Trigger>(
        "~/initialization_complete", 
        std::bind(
            &KinematicsCalculator::initialization_complete, 
            this,
            std::placeholders::_1, 
            std::placeholders::_2)
    );
}

auto KinematicsCalculator::initialize_servo_angle_relation_map() -> void {
    this->servo_angle_relation_map = {
        { 2, ServoAngleRelation{2, {240, 0},    5, {-120, 120}} },
        { 3, ServoAngleRelation{3, {240, 10},   4, {-30, 200}} },
        { 4, ServoAngleRelation{4, {0, 240},    3, {-120, 120}} },
        { 5, ServoAngleRelation{5, {210, 30},   2, {-180, 0}} },
        { 6, ServoAngleRelation{6, {0, 190},    1, {-120, 70}} }
    };

    this->theta_interval_map = {
        { 1, {-120, 70} },
        { 2, {-180, 0} },
        { 3, {-120, 120}, },
        { 4, {-30, 200} },
        { 5, {-120, 120} }
    };
}


auto KinematicsCalculator::print_solutions(const std::vector<Solution>& solutions) -> void {
    for (auto s : solutions) {
        std::string str;
        std::string str2;

        uint8_t i = 1;
        for (auto pair : s.theta_value_map) {
            char buf[40];
            std::sprintf(buf, "Θ%d: %f ", i++, pair.second);

            str += buf;

            std::sprintf(buf, "Servo%d: %f ", (7 - i + 1), theta_to_servo_angle(i-1, pair.second).second);

            str2 += buf;
        }
        str += "\n";
        str2 += "\n";

        RCLCPP_INFO(rclcpp::get_logger(""), "%s", str.c_str());
        // RCLCPP_INFO(rclcpp::get_logger(""), "%s", str2.c_str());
    }
}

auto main(int argc, const char* argv[]) -> int {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KinematicsCalculator>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}




/////////////////////////////////