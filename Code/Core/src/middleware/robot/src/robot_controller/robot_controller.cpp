//////////* Headers *//////////

#include "robot_controller.h"

/* Core */
//// Kinematics
#include "kinematics_msgs/srv/position.hpp"
#include "part.h"
//// Hardware
#include "peripheral_request.h"
#include "gui_msgs/msg/command.hpp"
#include "peripheral_msgs/msg/bus_servo.hpp"
#include "peripheral_msgs/srv/bus_servo_request.hpp"
#include "peripheral_msgs/srv/buzzer_request.hpp"
#include "peripheral_msgs/srv/led_request.hpp"

/* ROS2 */
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <rclcpp/executors.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/future_return_code.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>

/* STD */
#include <cstdint>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

///////////////////////////////

//////////* Global Variables *//////////

std::thread::id main_thread_id;

////////////////////////////////////////

//////////* Functions *//////////

RobotController::RobotController() 
    :Node("robot_controller")
{
    initialize();

    grab_a_cube();
}

auto RobotController::set_servo_pos(const peripheral_msgs::msg::BusServo::_id_type& id, 
                                    const peripheral_msgs::msg::BusServo::_angle_type& angle, 
                                    const peripheral_msgs::msg::BusServo::_duration_type& duration) -> void 
{
    auto servo = peripheral_msgs::msg::BusServo();
    servo.id = id;
    servo.angle = angle;
    servo.duration = duration;

    set_servo_pos({servo});
}


auto RobotController::set_servo_pos(std::vector<peripheral_msgs::msg::BusServo> servos) -> void
{
    // Print log
    for (const auto& servo : servos) 
        RCLCPP_INFO(rclcpp::get_logger(""), "Servo Id: %d, Angle: %d°, Duration: %.2fs", servo.id, servo.angle, servo.duration);

    auto max_it = std::max_element(servos.begin(), servos.end(), 
    [](const peripheral_msgs::msg::BusServo& a, peripheral_msgs::msg::BusServo& b) {
        return a.duration < b.duration;
    });
    size_t max_duration = max_it->duration * 1000;

    // Generate servo message
    auto request = std::make_shared<peripheral_msgs::srv::BusServoRequest::Request>();
    request->type = static_cast<uint8_t>(BusServoRequestType::SET_ROTAION_ANGLE_AND_DURATION);
    request->servos = servos;

    // Send request
    this->cli_servo->async_send_request(request);

    std::this_thread::sleep_for(std::chrono::milliseconds(max_duration));
}

auto RobotController::set_buzzer(const std::vector<peripheral_msgs::msg::Buzzer>& buzzers) -> void {
    for (auto buzzer : buzzers) {
        RCLCPP_INFO(
            rclcpp::get_logger(""), 
            "Published Buzzer State: freq=%d, on_duration=%.2f, off_duration=%.2f, repeat=%d",
            buzzer.frequency,
            buzzer.on_duration,
            buzzer.off_duration,
            buzzer.repeat_count
        );
    }

    auto request = std::make_shared<peripheral_msgs::srv::BuzzerRequest::Request>();
    request->buzzers = buzzers;

    this->cli_buzzer->async_send_request(request);
}


auto RobotController::set_buzzer(peripheral_msgs::msg::BuzzerRequest::_frequency_type freq, 
                                 peripheral_msgs::msg::BuzzerRequest::_on_duration_type on_duration, 
                                 peripheral_msgs::msg::BuzzerRequest::_off_duration_type off_duration, 
                                 peripheral_msgs::msg::BuzzerRequest::_repeat_count_type repeat_count) -> void 
{
    auto buzzer = peripheral_msgs::msg::Buzzer();
    buzzer.frequency = freq;
    buzzer.on_duration = on_duration;
    buzzer.off_duration = off_duration;
    buzzer.repeat_count= repeat_count;

    // Send message
    set_buzzer({ buzzer });
}

auto RobotController::set_led(const std::vector<peripheral_msgs::msg::LED>& leds) -> void {
    for (auto led : leds) {
        RCLCPP_INFO(
            rclcpp::get_logger(""), 
            "LED ID: %d, On Duration: %.2fs, Off Duration: %.2fs, Repeat Count: %d", 
            led.id,
            led.on_duration,
            led.off_duration,
            led.repeat_count
        );
    }

    // Create request
    auto request = std::make_shared<peripheral_msgs::srv::LEDRequest::Request>();
    request->leds = leds;

    this->cli_led->async_send_request(request);
}


auto RobotController::set_led(peripheral_msgs::msg::LED::_id_type led_id, 
                              peripheral_msgs::msg::LED::_on_duration_type on_duration, 
                              peripheral_msgs::msg::LED::_off_duration_type off_duration, 
                              peripheral_msgs::msg::LED::_repeat_count_type repeat_count) -> void
{
    auto led = peripheral_msgs::msg::LED();
    led.id = led_id;
    led.on_duration = on_duration;
    led.off_duration = off_duration;
    led.repeat_count = repeat_count;
    
    set_led({ led });
}

auto RobotController::set_end_effector_pos(double x, double y, double z, std::pair<double, double> pitch_range)-> bool {
    auto request = std::make_shared<kinematics_msgs::srv::Angles::Request>();
    request->part = static_cast<uint8_t>(Part::END_EFFECTOR);
    request->pose.position.x = x;
    request->pose.position.y = y;
    request->pose.position.z = z;
    request->pitch_range.emplace_back(pitch_range.first);
    request->pitch_range.emplace_back(pitch_range.second);

    auto future = this->cli_kinematics_calculator->async_send_request(request);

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

            return false;
        }
    }

    auto response = future.get();
    if (!response->success) {
        RCLCPP_INFO(rclcpp::get_logger(""), "No solutions.");
        return false;
    }

    set_servo_pos(response->servos);

    return true;
}

auto RobotController::grab_a_cube() -> void {
    std::this_thread::sleep_for(std::chrono::seconds(1));

    auto request = std::make_shared<kinematics_msgs::srv::Position::Request>();

    auto future = this->cli_object_pos->async_send_request(request);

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

            return;
        }
    }

    // Get response
    auto response = future.get();
    if (!response->success) {
        RCLCPP_INFO(rclcpp::get_logger(""), "Failed to get object's position.");
        return;
    }

    RCLCPP_INFO(
        this->get_logger(), 
        "X: %f, Y:%f, Z: %f", 
        response->position.x,
        response->position.y,
        response->position.z
    );

    if (!set_end_effector_pos(response->position.x-0.02,response->position.y, response->position.z/2, { 135, 180}))
        return;

    set_servo_pos(1, 120, 2);

    set_servo_pos(4, 120, 2);
}

auto RobotController::read_servo_pos(const std::vector<peripheral_msgs::msg::BusServo::_id_type>& ids) -> void {
    // Create request
    auto request = std::make_shared< peripheral_msgs::srv::BusServoRequest::Request>();
    request->type = static_cast<uint8_t>(BusServoRequestType::READ_ANGLE);

    for (const auto& id : ids) {
        // Generate servo message
        auto servo = peripheral_msgs::msg::BusServo();
        servo.id = id;
        
        request->servos.emplace_back(servo);
    }
    
    // Print request
    std::stringstream stream;
    stream << "Read servos' angle: ";
    for (auto it = ids.begin(); it != ids.end(); it++) 
        stream << (int)*it << ((it != ids.end() - 1) ? ", " : "");
    RCLCPP_INFO(rclcpp::get_logger(""), "%s", stream.str().c_str());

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

            return;
        }
    }

    // Get response
    auto response = future.get();

    RCLCPP_INFO(this->get_logger(), "Get response.");

    // Print response
    for (const auto& servo : response->servos) 
        RCLCPP_INFO(rclcpp::get_logger(""), "Servo Id: %d, Angle: %d", (int)servo.id, (int)servo.angle);
}


auto RobotController::receive_control_panel_msg(const gui_msgs::msg::Command& msg) -> void {
    RCLCPP_INFO(this->get_logger(), "Get a command.");
    set_servo_pos(msg.servo_id, msg.angle, 1);
}


auto RobotController::initialization_complete([[maybe_unused]]const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                              const std::shared_ptr<std_srvs::srv::Trigger::Response> response) -> void 
{
    response->success = true;
}

auto RobotController::initialize() -> void {
    // Hardware
    initialize_board_controller();
    initialize_buzzer();
    initialize_led();
    initialize_servos();
    // Functional
    initialize_kinematics_calculator();
    initialize_vision();
    // Application
    initialize_control_panel();

    // Complete initialization and notify all other nodes
    this->srv_ini = this->create_service<std_srvs::srv::Trigger>(
        "~/initialization_complete", 
        std::bind(&RobotController::initialization_complete, this, std::placeholders::_1, std::placeholders::_2)
    );
}

auto RobotController::initialize_board_controller() -> void {
    // Wait for board controller
    this->cli_board_controller_ready = this->create_client<std_srvs::srv::Trigger>("/board_controller/initialization_complete");
    this->cli_board_controller_ready->wait_for_service();
}

auto RobotController::initialize_buzzer() -> void {
    // Wait for board buzzer
    this->cli_buzzer_ready = this->create_client<std_srvs::srv::Trigger>("/buzzer/initialization_complete");
    this->cli_buzzer_ready->wait_for_service();

    // Create a publisher for buzzer
    this->cli_buzzer = this->create_client<peripheral_msgs::srv::BuzzerRequest>("/buzzer/request");
}

auto RobotController::initialize_led() -> void {
    // Wait for LED
    this->cli_led_ready = this->create_client<std_srvs::srv::Trigger>("/led/initialization_complete");
    this->cli_led_ready->wait_for_service();

    this->cli_led = this->create_client<peripheral_msgs::srv::LEDRequest>("/led/request");
}

auto RobotController::initialize_servos() -> void {
    // Create callback group
    this->cli_servo_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Wait for servo
    this->cli_servo_ready = this->create_client<std_srvs::srv::Trigger>("/bus_servo/initialization_complete");
    this->cli_servo_ready->wait_for_service();

    // Create clients
    this->cli_led = this->create_client<peripheral_msgs::srv::LEDRequest>("/led/request");
    this->cli_led->wait_for_service();

    this->cli_servo = this->create_client<peripheral_msgs::srv::BusServoRequest>("/bus_servo/request");
    this->cli_servo->wait_for_service();

    // Set servos' positions
    std::vector<peripheral_msgs::msg::BusServo> servos_positions = {
        peripheral_msgs::msg::BusServo{}.set__id(1).set__angle(0).set__duration(2),
        peripheral_msgs::msg::BusServo{}.set__id(2).set__angle(120).set__duration(2),
        peripheral_msgs::msg::BusServo{}.set__id(3).set__angle(30).set__duration(2),
        peripheral_msgs::msg::BusServo{}.set__id(4).set__angle(195).set__duration(2),
        peripheral_msgs::msg::BusServo{}.set__id(5).set__angle(140).set__duration(2),
        peripheral_msgs::msg::BusServo{}.set__id(6).set__angle(120).set__duration(2),
    };

    set_servo_pos(servos_positions);
}

auto RobotController::initialize_kinematics_calculator() -> void {
    // Wait for kinematics calculator
    this->cli_kinematics_calculator_ready = this->create_client<std_srvs::srv::Trigger>("/kinematics_calculator/initialization_complete");
    this->cli_kinematics_calculator_ready->wait_for_service();

    this->cli_kinematics_calculator = this->create_client<kinematics_msgs::srv::Angles>("/kinematics_calculator/angles");
}


auto RobotController::initialize_vision() -> void {
    // Wait for vision
    this->cli_vision_ready = this->create_client<std_srvs::srv::Trigger>("/vision/initialization_complete");
    this->cli_vision_ready->wait_for_service();

    this->cli_object_pos = this->create_client<kinematics_msgs::srv::Position>("/vision/object/position");
}

auto RobotController::initialize_control_panel() -> void {
    this->sub_gui = this->create_subscription<gui_msgs::msg::Command>(
        "/control_panel/command",
        1,
        std::bind(&RobotController::receive_control_panel_msg, this, std::placeholders::_1)
    );
}

auto main(int argc, char** argv) -> int {
    main_thread_id = std::this_thread::get_id();

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotController>());
    rclcpp::shutdown();

    return 0;
}

/////////////////////////////////