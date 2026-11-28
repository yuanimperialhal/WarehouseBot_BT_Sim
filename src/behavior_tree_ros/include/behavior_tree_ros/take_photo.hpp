#pragma once
 
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <behaviortree_cpp_v3/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace std;

class TakePhoto : public BT::StatefulActionNode
{
public:
    TakePhoto(const string& name, const BT::NodeConfiguration& config,
              rclcpp::Node::SharedPtr node);
    
    static BT::PortsList providedPorts();

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    using Image = sensor_msgs::msg::Image;
    using Clock = std::chrono::steady_clock;

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<Image>::SharedPtr subscription_;
    Image::ConstSharedPtr image_;

    string folder_;
    int64_t started_ns_ = 0;
    Clock::time_point deadline_;
};