#ifndef VISION_H
#define VISION_H

//////////* Headers *//////////

/* Core */
#include "peripheral_msgs/srv/camera_request.hpp"
#include "kinematics_msgs/srv/pose.hpp"
#include "kinematics_msgs/srv/position.hpp"

/* Eigen */
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/src/Core/Matrix.h>

/* ROS */
#include <queue>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "sensor_msgs/msg/image.hpp"
#include "std_srvs/srv/trigger.hpp"

/* OpenCV */
#include <opencv2/core.hpp>

/* YAML-CPP*/
#include <yaml-cpp/node/node.h>

/* STD */
#include <string>

///////////////////////////////

//////////* Enumerates *//////////


//////////////////////////////////

//////////* Classes *//////////
class Color {
public:
    enum Type {
        NONE,
        BLUE,
        GREEN,
        RED,
    };

public:
    Color(const Type& type) { this->type = type; }
    Color(const std::string& type);

public:
    static auto to_type(const std::string& type) -> Type;

    auto to_string() -> std::string;

private:
    Type type;
};

class Vision : public rclcpp::Node {
public:
    Vision();

private:
    // Callback
    auto initialization_complete([[maybe_unused]]const std_srvs::srv::Trigger::Request::SharedPtr request, const std_srvs::srv::Trigger::Response::SharedPtr response) -> void;

    auto get_object_position([[maybe_unused]]const kinematics_msgs::srv::Position::Request::SharedPtr request, const kinematics_msgs::srv::Position::Response::SharedPtr response) -> void;

    auto receive_bgr_frame(const sensor_msgs::msg::Image& msg) -> void;
    auto receive_depth_frame(const sensor_msgs::msg::Image& msg) -> void;
    auto receive_infrared_frame(const sensor_msgs::msg::Image& msg) -> void;

    // Convert
    auto pixels_to_world_coordinate(const Eigen::Vector2d& pos) -> Eigen::Vector3d;

    // Initialization
    auto initialize() -> void;
    auto initialize_camera_module() -> void;
    auto initialize_kinematics_calculator_module() -> void;

    // Load
    auto load_config(const std::string& path) -> YAML::Node;

    // Get
    auto get_wrist_pose() -> Eigen::Matrix4d;
    auto get_extrinsic_params() -> void;
    auto get_intrinsic_params() -> void;

    // Recognition
    auto recognize_color(const sensor_msgs::msg::Image& msg, Color color) -> std::pair<bool, sensor_msgs::msg::Image>;
    auto find_center_point(const sensor_msgs::msg::Image& msg) -> std::pair<bool, Eigen::Vector3d>;

private:
    // Callback group
    rclcpp::CallbackGroup::SharedPtr cli_object_pos_cb_group;

    // Config
    YAML::Node color;
    YAML::Node calibration;

    // Matrix
    Eigen::Matrix3d K;
    Eigen::Matrix4d T;

    // Message Queue
    std::queue<sensor_msgs::msg::Image> queue_bgr_msg;
    std::queue<sensor_msgs::msg::Image> queue_infrared_msg;
    std::queue<sensor_msgs::msg::Image> queue_depth_msg;

    // Client
    rclcpp::Client<kinematics_msgs::srv::Pose>::SharedPtr cli_kinematics_calculator;
    rclcpp::Client<peripheral_msgs::srv::CameraRequest>::SharedPtr cli_camera_request;

    // Subscription
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_bgr_frame;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_frame;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_infrared_frame;

    // Service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_init;
    rclcpp::Service<kinematics_msgs::srv::Position>::SharedPtr srv_object_pos;
};

///////////////////////////////

#endif