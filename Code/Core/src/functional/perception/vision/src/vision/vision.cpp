//////////* Headers *//////////
#include "vision.h"

/* Core */
#include "kinematics_msgs/srv/pose.hpp"
#include "kinematics_msgs/srv/position.hpp"
#include "math.h"
#include "kinematics.h"
#include "part.h"
#include "peripheral_msgs/srv/camera_request.hpp"
#include "peripheral_request.h"
/* Eigen */
#include <chrono>
#include <cstdint>
#include <eigen3/Eigen/src/Core/Matrix.h>
#include <eigen3/Eigen/src/Core/util/Constants.h>

/* OpenCV */
#include <exception>
#include <opencv2/core.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

/* ROS */
#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/future_return_code.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_srvs/srv/trigger.hpp"

/* YAML-CPP */
#include <rclcpp/qos.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/utilities.hpp>
#include <thread>
#include <yaml-cpp/node/node.h>
#include <yaml-cpp/node/parse.h>
#include <yaml-cpp/yaml.h>

/* STD */
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <vector>
#include <memory>

///////////////////////////////

//////////* Macros *//////////

#define QUEUE_MAX_SIZE 5

//////////////////////////////


//////////* Global Variables *//////////

std::thread::id main_thread_id;

double perpendicular_distance_between_link4_and_camera_z_axes = 0.04;

////////////////////////////////////////

//////////* Functions *//////////

Color::Color(const std::string& type) {
    this->type = this->to_type(type);
}

auto Color::to_type(const std::string& type) -> Color::Type {
    if (type == "blue")
        return Type::BLUE;
    else if (type == "green")
        return Type::GREEN;
    else if (type == "red")
        return Type::RED;

    return Type::NONE;
}
auto Color::to_string() -> std::string {
    switch (this->type) {
        case Type::BLUE: return "blue";
        case Type::GREEN: return "green";
        case Type::RED: return "red";
        default: return "";
    }
}

Vision::Vision() 
    :Node("vision")
{
    initialize();
}

auto Vision::initialization_complete([[maybe_unused]]const std_srvs::srv::Trigger::Request::SharedPtr request, const std_srvs::srv::Trigger::Response::SharedPtr response) -> void {
    response->success = true;
}

auto Vision::get_object_position([[maybe_unused]]const kinematics_msgs::srv::Position::Request::SharedPtr request, 
                                 const kinematics_msgs::srv::Position::Response::SharedPtr response) -> void 
{
    get_extrinsic_params();

    sensor_msgs::msg::Image msg;
    sensor_msgs::msg::Image thresholded_frame_msg;
    
    while (rclcpp::ok()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        // Update extrinsic parameters
        RCLCPP_INFO(this->get_logger(), "Finding object...");

        try {
            if (queue_bgr_msg.empty())
                continue;

            msg = queue_bgr_msg.front();
        } catch (const std::exception& e) {
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: %s", 
                __FILE__, 
                __FUNCTION__,
                __LINE__, 
                e.what()
            );

            continue;
        }

        auto res = recognize_color(msg, Color(Color::RED));
        if (res.first)  {
            thresholded_frame_msg = res.second;
            break;
        }
    }

    auto _res = find_center_point(thresholded_frame_msg);
    if (!_res.first) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Failed to find center point.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return;
    }

    auto P = _res.second;
    response->position.x = P.x();
    response->position.y = P.y();
    response->position.z = P.z();
    response->success = true;
}



auto Vision::receive_bgr_frame(const sensor_msgs::msg::Image& msg) -> void {
    auto cv_image = cv_bridge::toCvCopy(msg, "bgr8");
    auto bgr_frame = cv_image->image;

    if (queue_bgr_msg.size() >= QUEUE_MAX_SIZE)
        queue_bgr_msg.pop();

    queue_bgr_msg.push(msg);

    cv::imshow("BGR", bgr_frame);
    cv::waitKey(1);
}

auto Vision::receive_depth_frame(const sensor_msgs::msg::Image& msg) -> void {
    auto cv_image = cv_bridge::toCvCopy(msg, "8UC1");
    auto depth_frame = cv_image->image;

    if (queue_depth_msg.size() >= QUEUE_MAX_SIZE)
        queue_depth_msg.pop();

    queue_depth_msg.push(msg);
    
    // cv::imshow("Depth", depth_frame);
    // cv::waitKey(1);
}

auto Vision::receive_infrared_frame(const sensor_msgs::msg::Image& msg) -> void {
    auto cv_image = cv_bridge::toCvCopy(msg, "16UC1");
    auto infrared_frame = cv_image->image;

    if (queue_infrared_msg.size() >= QUEUE_MAX_SIZE)
        queue_infrared_msg.pop();

    queue_infrared_msg.push(msg);

    // cv::imshow("Infrared", infrared_frame);
    // cv::waitKey(1);
}

auto Vision::pixels_to_world_coordinate(const Eigen::Vector2d& pos) -> Eigen::Vector3d {
    // Convert the pixel coordinate to homogeneous form.
    Eigen::Vector3d p = { pos.x(), pos.y(), 1 };

    // Prepare some parameters
    auto inv_K = this->K.inverse();

    auto R = this->T.block(0, 0, 3, 3);
    auto t = this->T.topRightCorner<3, 1>();
    
    auto R_T = R.transpose();
    
    /*
     * Calculate Scale(λ)：
     * 
     * Pc = R * Pw + t  ==>  Pw = R^T * Pc - R^T * t (1)
     * λ * p = K * Pc   ==>  Pc = λ * K^-1 * p       (2)
     * Substitute equation (2) into (1), get Pw = R^T * λ * K^-1 * p - R^T * t
     * 
     * We choose an arbitary 3D coordinate on ground which Z-component equals 0(Zw = 0).
     * So, for Z-component, assume Zw = 0, then we get:
     *      Zw = R^T * Zc - R^T * t   
     * ==>  R^T * Zc - R^T * t  = 0   
     * ==>  R^T * λ * K^-1 * Zc - R^T * t  = 0  
     * ==>  λ = R^T * t /  R^T * K^-1 * Zc
     */

    auto scale =  (R_T * t)[2] / (R_T * inv_K * p)[2];

    // Calculate camera coordinate (Pc = λ * K^-1 * p )
    auto Pc = scale * inv_K * p;

    // Calculate world coordinate (Pw = R^T * Pc - R^T * t)
    Eigen::Vector3d Pw = R_T * Pc - R_T * t;
    Pw.z() = 0.03;
    nsimplify(Pw);

    return Pw;
}


auto Vision::initialize() -> void {
    initialize_camera_module();
    initialize_kinematics_calculator_module();

    // Load config
    this->color = load_config(std::filesystem::current_path().string() + "/src/functional/perception/vision/config/color.yaml");
    this->calibration = load_config(std::filesystem::current_path().string() + "/src/functional/perception/vision/config/calibration.yaml");

    // Get extrinsic parameters
    get_intrinsic_params();
    get_extrinsic_params();

    // Callback group
    this->cli_object_pos_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // Create Services
    this->srv_object_pos = this->create_service<kinematics_msgs::srv::Position>(
        "~/object/position",
        std::bind(&Vision::get_object_position, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(),
        this->cli_object_pos_cb_group
    );

    // Complete initialization and notify all other nodes
    this->srv_init = this->create_service<std_srvs::srv::Trigger>(
        "~/initialization_complete", 
        std::bind(&Vision::initialization_complete, this, std::placeholders::_1, std::placeholders::_2)
    );
}

// Create subscriptions
auto Vision::initialize_camera_module() -> void {
    // Subscriptions
    this->sub_bgr_frame = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/frame/bgr", 
        1, 
        std::bind(&Vision::receive_bgr_frame, this, std::placeholders::_1)
    );

    this->sub_depth_frame = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/frame/depth", 
        1, 
        std::bind(&Vision::receive_depth_frame, this, std::placeholders::_1)
    );

    this->sub_infrared_frame = this->create_subscription<sensor_msgs::msg::Image>(
        "/camera/frame/infrared", 
        1, 
        std::bind(&Vision::receive_infrared_frame, this, std::placeholders::_1)
    );

    this->cli_camera_request =  this->create_client<peripheral_msgs::srv::CameraRequest>("/camera/request");
    this->cli_camera_request->wait_for_service();
}

auto Vision::initialize_kinematics_calculator_module() -> void {
    this->cli_kinematics_calculator = this->create_client<kinematics_msgs::srv::Pose>("/kinematics_calculator/pose");
    this->cli_kinematics_calculator->wait_for_service();
}


auto Vision::load_config(const std::string& path) -> YAML::Node {
    YAML::Node node;

    try  {
        node = YAML::LoadFile(path);
    } catch (YAML::BadFile& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );

        return node;
    }

    return node;
}

auto Vision::get_wrist_pose() -> Eigen::Matrix4d {
    auto request = std::make_shared<kinematics_msgs::srv::Pose::Request>();
    request->part = static_cast<uint8_t>(Part::WRIST);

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

            return {};
        }
    }

    auto response = future.get();
    if (!response->success) {
        RCLCPP_INFO(rclcpp::get_logger(""), "Failed to get the wrist pose.");

        return {};
    }

    return Eigen::Matrix<double, 4, 4, Eigen::RowMajor>( response->pose.data() );
}


auto Vision::get_extrinsic_params() -> void {
   /* Get wrist pose */
    auto wrist_pose = get_wrist_pose();

    /* Calculate extrinsic parameters */
    // Add a translation along X axis and a rotation about Z axis to robot wrist tranformation matrix
    Eigen::Matrix4d D_X{
        {1, 0, 0, -perpendicular_distance_between_link4_and_camera_z_axes},
        {0, 1, 0, 0},
        {0, 0, 1, 0},
        {0, 0, 0, 1}
    };
    
    double theta = 90;
    Eigen::Matrix4d R_Z_theta {
        {std::cos(deg_to_rad(theta)), -std::sin(deg_to_rad(theta)), 0,   0},
        {std::sin(deg_to_rad(theta)), std::cos(deg_to_rad(theta)), 0,   0},
        {0,                                     0,                                     1,   0},
        {0,                                     0,                                     0,   1}
    };
    nsimplify(R_Z_theta);
    
    Eigen::Matrix4d T = wrist_pose * D_X * R_Z_theta;

    // Add offset along X axis
    auto offset_X = 0.0;

    try {
        offset_X = this->calibration["kinematics"]["offset"].begin()->as<double>();
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );

        offset_X = 0.0;
    }

    T(0, 3) += offset_X;

    // Get the camera frame with repect to base frame
    this->T = invert_transformation_matrix(T);

    std::cout << wrist_pose << std::endl;
}

auto Vision::get_intrinsic_params() -> void {
    auto request = std::make_shared<peripheral_msgs::srv::CameraRequest::Request>();
    request->type = static_cast<uint8_t>(CameraRequestType::QUERY_CAMERA_INFO);

    auto future = this->cli_camera_request->async_send_request(request);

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

    auto response = future.get();
    if (!response->success) {
        RCLCPP_INFO(rclcpp::get_logger(""), "Failed to get the camera information.");
        return;
    }

    auto it = std::find_if(
        response->camera_info_array.begin(), 
        response->camera_info_array.end(), 
        [](const sensor_msgs::msg::CameraInfo& info){
            return info.header.frame_id == "rgb"; 
        }
    );

    if (it == response->camera_info_array.end()) {
        RCLCPP_INFO(rclcpp::get_logger(""), "Failed to get the camera RGB information.");
        return;
    }

    this->K = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(it->k.data());
}


auto Vision::recognize_color(const sensor_msgs::msg::Image& msg, 
                             Color color)-> std::pair<bool, sensor_msgs::msg::Image>
{
    // Get BGR frame
    cv_bridge::CvImagePtr cv_image;
    try {
        cv_image = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );

        return { false, sensor_msgs::msg::Image() };
    }
    auto bgr_frame = cv_image->image;

    if (bgr_frame.empty())
        return { false, sensor_msgs::msg::Image() };

    // Reduce BGR noise
    cv::Mat blured_bgr_frame;
    cv::GaussianBlur(bgr_frame, blured_bgr_frame, {3, 3}, 3);
    
    // Convert BGR to LAB
    cv::Mat lab_frame;
    cv::cvtColor(blured_bgr_frame, lab_frame, cv::COLOR_BGR2Lab);

    // Convert LAB to threthord
    cv::Mat thresholded_frame;
    auto lowverb = this->color[color.to_string()]["min"].as<std::vector<int>>();
    auto upperb = this->color[color.to_string()]["max"].as<std::vector<int>>();
    cv::inRange(lab_frame, lowverb, upperb, thresholded_frame);

    // Find color contours
    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(thresholded_frame, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    if (contours.empty())
        return { false, sensor_msgs::msg::Image() };

    auto max_it = std::max_element(contours.begin(), contours.end(), 
    [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
        return cv::contourArea(a) < cv::contourArea(b);
    });

    if (max_it == contours.end()) 
        return { false, sensor_msgs::msg::Image() };

    auto area = std::abs(cv::contourArea(*max_it));
    if (area < 1000) 
        return { false, sensor_msgs::msg::Image() };

    RCLCPP_INFO(rclcpp::get_logger(""), "Detected %s", color.to_string().c_str());

    auto thresholded_frame_msg = cv_bridge::CvImage(
        std_msgs::msg::Header(), 
        sensor_msgs::image_encodings::MONO8,
        thresholded_frame
    ).toImageMsg();

    return { true, *thresholded_frame_msg };
}


auto Vision::find_center_point(const sensor_msgs::msg::Image& msg) -> std::pair<bool, Eigen::Vector3d> {
    cv_bridge::CvImagePtr cv_image;
    try {
        cv_image = cv_bridge::toCvCopy(msg, "mono8");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: %s", 
            __FILE__, 
            __FUNCTION__,
            __LINE__, 
            e.what()
        );

        return { false, Eigen::Vector3d{} };
    }
    auto gray_frame = cv_image->image;

    if (gray_frame.empty())
        return { false, Eigen::Vector3d{} };

    // Find color contours
    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(gray_frame, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    if (contours.empty()) 
        return { false, Eigen::Vector3d{} };

    auto max_it = std::max_element(contours.begin(), contours.end(), 
    [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
        return cv::contourArea(a) < cv::contourArea(b);
    });


    if (max_it == contours.end()) 
        return { false, Eigen::Vector3d{} };

    auto rect = cv::minAreaRect(*max_it);
    RCLCPP_INFO(rclcpp::get_logger(""), "Center: (%f, %f)", rect.center.x, rect.center.y);
    RCLCPP_INFO(rclcpp::get_logger(""), "Angle: %f", rect.angle);

    auto P = pixels_to_world_coordinate({ rect.center.x, rect.center.y });

    RCLCPP_INFO(rclcpp::get_logger(""), "Wolrd Coordinate: (%f, %f, %f)", P.x(), P.y(), P.z());

    return { true, P };
}


auto main(int argc, char** argv) -> int {
    main_thread_id = std::this_thread::get_id();

    rclcpp::init(argc, argv);

    auto node = std::make_shared<Vision>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}

/////////////////////////////////