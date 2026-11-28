#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <optional>
#include <future>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <behaviortree_cpp_v3/action_node.h>

class CheckStation : public BT::StatefulActionNode
{
public:
    using Trigger = std_srvs::srv::Trigger;
    using Client = rclcpp::Client<Trigger>;
    using Clock = std::chrono::steady_clock;

    CheckStation(const std::string& name, const BT::NodeConfiguration& config,rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();
    
    BT::NodeStatus onStart() override;//它只有分号，没有函数体，意思是“有这个函数，具体实现放在别处”。 这叫函数声明。
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    void clearPending();

    rclcpp::Node::SharedPtr node_;
    Client::SharedPtr client_;
    std::optional<Client::FutureAndRequestId> pending_;
    Clock::time_point deadline_;   

};                