//////////* Headers *//////////
#include "kinematics_calculator.h"

/* Core */
//// Kinematics
#include "forward_kinematics.h"
#include "inverse_kinematics.h"
#include "kinematics_msgs/srv/pose.hpp"
#include "part.h"
//// Hardware
#include "peripheral_request.h"
#include "peripheral_msgs/msg/bus_servo.hpp"
//// Global
#include "math.h"
#include "peripheral_msgs/srv/bus_servo_request.hpp"
#include "utility.hpp"

/* Eigen */
#include <chrono>
#include <eigen3/Eigen/src/Core/Matrix.h>

/* ROS */
#include <exception>
#include <rclcpp/executors.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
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
#include <thread>
#include <vector>

///////////////////////////////

//////////* Global Variables *//////////

std::thread::id main_thread_id;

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

auto KinematicsCalculator::calculate_pose(std::shared_ptr<kinematics_msgs::srv::Pose::Request> request, 
                                          std::shared_ptr<kinematics_msgs::srv::Pose::Response> response) -> void 
{
    auto servos = read_bus_servo_angles();
    if (servos.empty()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Faild to read servo angles.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return;
    }

    for (auto servo : servos)
        RCLCPP_INFO(this->get_logger(), "Servo%d Angle: %d", servo.id, servo.angle);

    SymEngine::DenseMatrix T;

    switch (static_cast<Part>(request->part)) {
    case Part::WRIST: T = this->wrist_kinematics_equation; break;
    case Part::END_EFFECTOR: T = this->end_effector_kinematics_equation; break;
    default: break;
    }

    auto theta1 = 0.0;
    auto theta2 = 0.0;
    auto theta3 = 0.0;
    auto theta4 = 0.0;
    auto theta5 = 0.0;

    try {
        theta1 = servo_angle_to_theta(6, servos.at(5).angle).second;
        theta2 = servo_angle_to_theta(5, servos.at(4).angle).second;
        theta3 = servo_angle_to_theta(4, servos.at(3).angle).second;
        theta4 = servo_angle_to_theta(3, servos.at(2).angle).second;
        theta5 = servo_angle_to_theta(2, servos.at(1).angle).second;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );

        response->success = false;

        return;
    }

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

    try {
        for (size_t i = 0; i < T.nrows(); i++) {
            for (size_t j = 0; j < T.ncols(); j++) 
                response->pose.emplace_back(get_value(T.get(i, j)));
        }
    } catch (const std::exception& e) {
         RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );


        response->success = false;

        return;
    }

    

    response->success = true;
}


auto KinematicsCalculator::calculate_angles(std::shared_ptr<kinematics_msgs::srv::Angles::Request> request, 
                                            std::shared_ptr<kinematics_msgs::srv::Angles::Response> response) -> void
{
    // Check pitch range
    if (request->pitch_range.empty()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Pitch range is empty.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return;
    }

    double pitch_left_boundary = 0;
    double pitch_right_boundary = 0;
    try  {
        pitch_left_boundary = request->pitch_range.at(0);
        pitch_right_boundary = request->pitch_range.at(1);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__,
            e.what()
        );
        
        return;
    }
    
    // Calculate servo angles
    std::vector<Solution> solutions;

    for (int i = 0; i < int(pitch_right_boundary - pitch_left_boundary); i++) {
        switch (static_cast<Part>(request->part)) {
            case Part::END_EFFECTOR: {
                solutions = InverseKinematics::calculate(
                    Eigen::Vector3d{
                        request->pose.position.x,
                        request->pose.position.y,
                        request->pose.position.z,
                    },
                    pitch_left_boundary + i,
                    this->theta_interval_map
                );

                RCLCPP_INFO(this->get_logger(), "Round: %d, Solution count: %ld", i, solutions.size());
            } break;
            default: break;
        }

        if (!solutions.empty())
            break;
    }
  
    if (solutions.empty()) {
        RCLCPP_INFO(rclcpp::get_logger(""), "No solutions.");

        response->success = false;
        return;
    }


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


auto KinematicsCalculator::test(KinematicsType type) -> void {
    switch (type) {
    case KinematicsType::FORWARD: {
        auto T = this->wrist_kinematics_equation;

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
        
        auto res = to_eigen_matrix(T);
        if (res.first) {
            // auto rpy = rotation_matrix_to_rpy(res.second.topLeftCorner<3, 3>());
        }

        auto solutions = InverseKinematics::calculate(T, this->theta_interval_map);

        print_solutions(solutions);
        // RCLCPP_INFO(rclcpp::get_logger(""), "===================");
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


auto KinematicsCalculator::generate_kinematics_equations() -> void {
    auto transformation_operators = ForwardKinematics::generate_transformation_operators({
        DHParameter(SymEngine::integer(0),          SymEngine::integer(0),          SymEngine::symbol("d1"),    SymEngine::symbol("Θ1")),
        DHParameter(SymEngine::symbol("α1"),     SymEngine::integer(0),          SymEngine::integer(0),         SymEngine::symbol("Θ2")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a2"),     SymEngine::integer(0),         SymEngine::symbol("Θ3")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a3"),     SymEngine::integer(0),         SymEngine::symbol("Θ4")),
        DHParameter(SymEngine::symbol("α4"),     SymEngine::integer(0),          SymEngine::symbol("d5"),    SymEngine::symbol("Θ5")),
    });

    this->wrist_kinematics_equation = ForwardKinematics::generate_equation(transformation_operators);

    transformation_operators = ForwardKinematics::generate_transformation_operators({
        DHParameter(SymEngine::integer(0),          SymEngine::integer(0),          SymEngine::symbol("d1"),    SymEngine::symbol("Θ1")),
        DHParameter(SymEngine::symbol("α1"),     SymEngine::integer(0),          SymEngine::integer(0),         SymEngine::symbol("Θ2")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a2"),     SymEngine::integer(0),         SymEngine::symbol("Θ3")),
        DHParameter(SymEngine::integer(0),          SymEngine::symbol("a3"),     SymEngine::integer(0),         SymEngine::symbol("Θ4")),
        DHParameter(SymEngine::symbol("α4"),     SymEngine::integer(0),          SymEngine::symbol("d5"),    SymEngine::symbol("Θ5")),
        DHParameter(SymEngine::integer(0),          SymEngine::integer(0),          SymEngine::symbol("d6"),    SymEngine::integer(0))
    });


    this->end_effector_kinematics_equation = ForwardKinematics::generate_equation(transformation_operators);
}


auto KinematicsCalculator::initialize() -> void {
    initialize_servo_angle_relation_map();
    initialize_servo_modlue();

    generate_kinematics_equations();

    // Create callback groups
    this->srv_pose_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Create services
    this->srv_angles = this->create_service<kinematics_msgs::srv::Angles>(
        "~/angles", 
        std::bind(
            &KinematicsCalculator::calculate_angles, 
            this, 
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    this->srv_pose = this->create_service<kinematics_msgs::srv::Pose>(
        "~/pose", 
        std::bind(
            &KinematicsCalculator::calculate_pose, 
            this, 
            std::placeholders::_1,
            std::placeholders::_2
        ),
        rclcpp::ServicesQoS(),
        srv_pose_cb_group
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

auto KinematicsCalculator::initialize_servo_modlue() -> void {
    this->cli_servo = this->create_client<peripheral_msgs::srv::BusServoRequest>("bus_servo/request");
    this->cli_servo->wait_for_service();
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

auto KinematicsCalculator::read_bus_servo_angles() -> std::vector<peripheral_msgs::msg::BusServo> {
    // Create request
    auto request = std::make_shared< peripheral_msgs::srv::BusServoRequest::Request>();
    request->type = static_cast<uint8_t>(BusServoRequestType::READ_ANGLE);

    for (int i = 1; i <= 6; i++) {
        // Generate servo message
        auto servo = peripheral_msgs::msg::BusServo();
        servo.id = i;
        
        request->servos.emplace_back(servo);
    }

    // Send request
    auto future = this->cli_servo->async_send_request(request);

    // Wait for response
    if (std::this_thread::get_id() == main_thread_id) {
         if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) != rclcpp::FutureReturnCode::SUCCESS)  {
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: Service call failed.", 
                __FILE__, 
                __FUNCTION__,
                __LINE__
            );
        }
    } else {
        if (future.wait_for(std::chrono::seconds(10)) !=  std::future_status::ready) {
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: Service call failed.", 
                __FILE__, 
                __FUNCTION__,
                __LINE__
            );

            return {};
        }
    }

    // Wait for response
    if (std::this_thread::get_id() == main_thread_id) {
         if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) != rclcpp::FutureReturnCode::SUCCESS)  {
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: Service call failed.", 
                __FILE__, 
                __FUNCTION__,
                __LINE__
            );
        }
    } else {
        if (future.wait_for(std::chrono::seconds(10)) !=  std::future_status::ready) {
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: Service call failed.", 
                __FILE__, 
                __FUNCTION__,
                __LINE__
            );

            return {};
        }
    }


    // Get response
    auto response = future.get();

    return response->servos;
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
    main_thread_id = std::this_thread::get_id();

    rclcpp::init(argc, argv);

    auto node = std::make_shared<KinematicsCalculator>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}




/////////////////////////////////