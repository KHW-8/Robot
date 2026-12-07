#ifndef CAMERA_H
#define CAMERA_H

//////////* Headers *//////////

/* Core */
#include "peripheral_msgs/srv/camera_request.hpp"

/* Deptrum */
#include <deptrum/device.h>
#include <deptrum/stream.h>
#include "deptrum/common_types.h"

/* OpenCV */
#include <opencv2/core.hpp>

/* ROS */
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <std_srvs/srv/trigger.hpp>

/* STD */
#include <thread>

///////////////////////////////

//////////* Classes *//////////

class Camera : public rclcpp::Node {
public:
    Camera();
    ~Camera();

private:
    // Callback
    auto initializetion_complete([[maybe_unused]]const std_srvs::srv::Trigger::Request::SharedPtr& request, const std_srvs::srv::Trigger::Response::SharedPtr& response) -> void;

    auto handle_request(const peripheral_msgs::srv::CameraRequest::Request::SharedPtr& request, const peripheral_msgs::srv::CameraRequest::Response::SharedPtr& response) -> void;

    // Conversion
    auto instric_param_to_camera_info(const deptrum::Intrinsic& param) -> sensor_msgs::msg::CameraInfo;

    // Initialization
    auto initialize() -> void;
    auto initialize_camera() -> bool;

    // Publish
    auto publish_images() -> void;

private:
    // Depth Camera
    std::shared_ptr<deptrum::stream::Device> device = nullptr;
    deptrum::stream::Stream *stream = nullptr;

    // Thread
    std::thread thread_publish_images;

    // Publisher
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_bgr_image;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_depth_image;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_infrared_image;

    // Service
    rclcpp::Service<peripheral_msgs::srv::CameraRequest>::SharedPtr srv_camera_request;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_ini;
};

///////////////////////////////

#endif