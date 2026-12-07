//////////* Headers *//////////
#include "camera.h"

/* Core */
#include "peripheral_request.h"

/* ROS */
#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include "peripheral_msgs/srv/camera_request.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include <std_msgs/msg/header.hpp>

/* STD */
#include <functional>
#include <thread>

///////////////////////////////

//////////* Functions *//////////

Camera::Camera() 
    : Node("camera")
{
    initialize();
}

Camera::~Camera() {
    // Stop the stream
    this->stream->Stop();
    this->device->DestroyStream(stream);

    // Close camera
    if (this->device->IsDeviceOpened())
        this->device->Close();

    // Waiting thread quit
    if (this->thread_publish_images.joinable())
        this->thread_publish_images.join();
}


auto Camera::initializetion_complete([[maybe_unused]]const std_srvs::srv::Trigger::Request::SharedPtr& request, 
                                     const std_srvs::srv::Trigger::Response::SharedPtr& response) -> void 
{
    response->success = true;
}

auto Camera::handle_request(const peripheral_msgs::srv::CameraRequest::Request::SharedPtr& request, 
                            const peripheral_msgs::srv::CameraRequest::Response::SharedPtr& response) -> void 
{
    switch (static_cast<CameraRequestType>(request->type)) {
    case CameraRequestType::QUERY_CAMERA_INFO: {
        deptrum::Intrinsic infrared_intrinsic_param;
        deptrum::Intrinsic rgb_intrinsic_param;
        deptrum::Extrinsic extrinsic_param;

        // Get camera parameters
        if (device->GetCameraParameters(
            infrared_intrinsic_param,
            rgb_intrinsic_param, 
            extrinsic_param
        ) != 0) 
        { 
            RCLCPP_ERROR(
                rclcpp::get_logger(""), 
                "File: %s, Function: %s, Line: %d, Error: Failed to get camera parameters.", 
                __FILE__, 
                __FUNCTION__,
                __LINE__
            );

            response->success = false;
            return;
        }

        auto infrared_info = instric_param_to_camera_info(infrared_intrinsic_param);
        infrared_info.header.frame_id = "infrared";
        auto rgb_info= instric_param_to_camera_info(rgb_intrinsic_param);
        rgb_info.header.frame_id = "rgb";

        response->camera_info_array.emplace_back(infrared_info);
        response->camera_info_array.emplace_back(rgb_info);
    } break;
    default: break;
    }

    response->success = true;
}


auto Camera::instric_param_to_camera_info(const deptrum::Intrinsic& param) -> sensor_msgs::msg::CameraInfo {
    sensor_msgs::msg::CameraInfo camera_info;

    // Width
    camera_info.width = param.cols;

    // Height
    camera_info.height = param.rows;

    /*
     * Calibration Matrix
     *
     *     [ fx, 0,  cx ]
     * K = [ 0,  fy, cy ]
     *     [ 0,  0,  1  ]
     */
    camera_info.k = {
        -param.focal_length[0],
        0,
        param.principal_point[0],
        0,
        -param.focal_length[1],
        param.principal_point[1],
        0,
        0,
        1
    };

    return camera_info; 
}

auto Camera::initialize() -> void {
    // Initialize camera
    if (initialize_camera()) 
        this->thread_publish_images = std::thread(&Camera::publish_images, this);
    else {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Failed to initialize camera.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return;
    }

    // Create publishers
    this->pub_bgr_image = this->create_publisher<sensor_msgs::msg::Image>("~/frame/bgr", 1);
    this->pub_depth_image = this->create_publisher<sensor_msgs::msg::Image>("~/frame/depth", 1);
    this->pub_infrared_image = this->create_publisher<sensor_msgs::msg::Image>("~/frame/infrared", 1);

    // Create services
    this->srv_camera_request = this->create_service<peripheral_msgs::srv::CameraRequest>(
        "~/request", 
        std::bind(&Camera::handle_request, this, std::placeholders::_1, std::placeholders::_2)
    );

    // Complete initialization and notify all other nodes
    this->srv_ini = this->create_service<std_srvs::srv::Trigger>(
        "~/initialization_complete", 
        std::bind(&Camera::initializetion_complete, this, std::placeholders::_1, std::placeholders::_2)
    );
}

auto Camera::initialize_camera() -> bool {
    // Get device list
    std::vector<deptrum::DeviceInformation> device_list;
    deptrum::stream::DeviceManager::GetInstance()->GetDeviceList(device_list);

    // Check device count
    if (device_list.empty()) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Line: %d, Error: No connected devices.", 
            __FILE__, 
            __LINE__
        );

        return false;
    }

    // Open device
    this->device = deptrum::stream::DeviceManager::GetInstance()->CreateDevice(device_list[0]);
    if (this->device->Open() != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Line: %d, Error: Failed to open depth camera.", 
            __FILE__, 
            __LINE__
        );

        return false;
    }

    // Acquire frame modes
    std::vector<std::tuple<deptrum::FrameMode, deptrum::FrameMode, deptrum::FrameMode> > frame_mode_vec;
    if (this->device->GetSupportedFrameMode(frame_mode_vec) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Line: %d, Error: Failed to acquire device supported frame modes.", 
            __FILE__, 
            __LINE__
        );

        return false;
    }

    auto ir_mode = std::get<0>(frame_mode_vec[0]);
    auto rgb_mode = std::get<1>(frame_mode_vec[0]);
    auto depth_mode = std::get<2>(frame_mode_vec[0]);

    // Set frame mode
    if (this->device->SetMode(ir_mode, rgb_mode, depth_mode) != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Failed to set frame mode.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return false;
    }


    // Create stream
    if (this->device->CreateStream(
        this->stream, 
        {
            deptrum::stream::StreamType::kRgb, 
            deptrum::stream::StreamType::kDepthIr
        }
    ) != 0) 
    {
        RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Failed to create stream.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return false;
    }

    if (this->stream->Start() != 0) {
         RCLCPP_ERROR(
            rclcpp::get_logger(""), 
            "File: %s, Function: %s, Line: %d, Error: Failed to start.", 
            __FILE__, 
            __FUNCTION__,
            __LINE__
        );

        return false;
    }

    return true;
}

auto Camera::publish_images() -> void {
    while (rclcpp::ok()) {
        deptrum::stream::StreamFrames frames;
        stream->GetFrames(frames);

        for (int i = 0; i < frames.count; i++) {
            auto frame = frames.frame_ptr[i];

            switch (frame->frame_type) {
            case deptrum::FrameType::kRgbFrame: { 
                // Acquire a BGR frame
                cv::Mat yuv_frame(frame->rows*1.5, frame->cols, CV_8UC1, frame->data.get());
                cv::Mat bgr_frame;
                cv::cvtColor(yuv_frame, bgr_frame, cv::COLOR_YUV2BGR_NV12);
                
                // Convert cv::Mat to sensor_msg::msg::Image
                auto msg = cv_bridge::CvImage(
                    std_msgs::msg::Header(), 
                    sensor_msgs::image_encodings::BGR8,
                    bgr_frame
                ).toImageMsg();

                // Publish a BGR frame
                this->pub_bgr_image->publish(*msg);
            } break;
            case deptrum::FrameType::kIrFrame: { 
                // Acquire an infrared frame
                auto infrared_frame = cv::Mat(frame->rows, frame->cols, CV_8UC1, frame->data.get());

                // Convert cv::Mat to sensor_msg::msg::Image
                    auto msg = cv_bridge::CvImage(
                    std_msgs::msg::Header(), 
                    sensor_msgs::image_encodings::TYPE_8UC1,
                    infrared_frame
                ).toImageMsg();

                // Publish an infrared frame
                this->pub_infrared_image->publish(*msg);
            } break;
            case deptrum::FrameType::kDepthFrame: { 
                auto depth_frame = cv::Mat(frame->rows, frame->cols, CV_16UC1, frame->data.get());

                // Convert cv::Mat to sensor_msg::msg::Image
                auto msg = cv_bridge::CvImage(
                    std_msgs::msg::Header(), 
                    sensor_msgs::image_encodings::TYPE_16UC1,
                    depth_frame
                ).toImageMsg();

                // Publish an infrared frame
                this->pub_depth_image->publish(*msg);
            } break;
            default: break;
            }
        }
    }
}

auto main(int argc, char** argv) -> int {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<Camera>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}

/////////////////////////////////