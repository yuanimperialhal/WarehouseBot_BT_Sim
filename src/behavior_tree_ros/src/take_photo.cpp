#include "take_photo.hpp"

#include <filesystem>
#include <stdexcept>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>

using namespace std;

TakePhoto::TakePhoto(const std::string& name, const BT::NodeConfiguration& config,
                     rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config), node_(node)
{
    // 当前仿真机器人的彩色相机话题。
    subscription_ = node_->create_subscription<Image>(
        "/intel_realsense_r200_depth/image_raw",
        rclcpp::SensorDataQoS().keep_last(1),
        [this](Image::ConstSharedPtr msg) { image_ = msg; });
}

BT::PortsList TakePhoto::providedPorts()
{
    return {
        BT::InputPort<std::string>("folder", "/tmp/bt_inspection", "Photo directory"),
        BT::OutputPort<std::string>("photo_path")
    };
}

BT::NodeStatus TakePhoto::onStart()
{
    image_.reset();

    if (!getInput<std::string>("folder", folder_) || folder_.empty()) {
        RCLCPP_ERROR(node_->get_logger(), "Photo: invalid folder -> FAILURE");
        return BT::NodeStatus::FAILURE;
    }

    started_ns_ = node_->now().nanoseconds();
    deadline_ = Clock::now() + 3s;

    RCLCPP_INFO(node_->get_logger(), "Photo: waiting for a new image -> RUNNING");
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus TakePhoto::onRunning()
{
    if (Clock::now() >= deadline_) {
        RCLCPP_ERROR(node_->get_logger(), "Photo: camera timeout -> FAILURE");
        return BT::NodeStatus::FAILURE;
    }

    if (!image_) return BT::NodeStatus::RUNNING;

    // 图片必须在本次拍照开始之后产生，而且不能已经过期。
    const auto stamp_ns = rclcpp::Time(image_->header.stamp).nanoseconds();
    const auto age_ns = node_->now().nanoseconds() - stamp_ns;

    if (stamp_ns <= started_ns_ || age_ns < 0 || age_ns > 1'000'000'000LL) {
        return BT::NodeStatus::RUNNING;
    }

    try {
        const auto frame = cv_bridge::toCvShare(image_, "bgr8");

        std::filesystem::create_directories(folder_);
        const auto id = std::chrono::system_clock::now().time_since_epoch().count();
        const auto filename = "photo_" + std::to_string(id) + ".jpg";
        const auto path = (std::filesystem::path(folder_) / filename).string();

        if (!cv::imwrite(path, frame->image)) {
            throw std::runtime_error("Cannot save image");
        }

        const auto output = setOutput<std::string>("photo_path", path);
        if (!output) throw std::runtime_error(output.error());

        RCLCPP_INFO(node_->get_logger(), "Photo: saved %s -> SUCCESS", path.c_str());
        image_.reset();
        return BT::NodeStatus::SUCCESS;
    }
    catch (const std::exception& error) {
        RCLCPP_ERROR(node_->get_logger(), "Photo: %s -> FAILURE", error.what());
        return BT::NodeStatus::FAILURE;
    }
}

void TakePhoto::onHalted()
{
    image_.reset();
    RCLCPP_INFO(node_->get_logger(), "Photo: halted");
}