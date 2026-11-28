#include "check_station.hpp"

using namespace std::chrono_literals;

CheckStation::CheckStation(const std::string& name, const BT::NodeConfiguration& config,
                           rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config), node_(node)
{
    client_ = node_->create_client<Trigger>("/check_station");
}

BT::PortsList CheckStation::providedPorts()
{
    return {BT::InputPort<double>("x"), BT::InputPort<double>("y")};
}


BT::NodeStatus CheckStation::onStart()
{
    clearPending();
    deadline_ = Clock::now() + 3s;
    RCLCPP_INFO(node_->get_logger(), "Station: checking...");
    return onRunning();
}

BT::NodeStatus CheckStation::onRunning()
{
    if (Clock::now() >= deadline_) {
        RCLCPP_WARN(node_->get_logger(), "Station: %s -> FAILURE",
                    pending_ ? "response timeout" : "service unavailable");
        clearPending();
        return BT::NodeStatus::FAILURE;
    }

    if (!pending_) {
        if (!client_->service_is_ready()) return BT::NodeStatus::RUNNING;
        pending_.emplace(client_->async_send_request(std::make_shared<Trigger::Request>()));
        RCLCPP_INFO(node_->get_logger(), "Station: request sent -> RUNNING");
        return BT::NodeStatus::RUNNING;
    }

    if (pending_->wait_for(0s) != std::future_status::ready) return BT::NodeStatus::RUNNING;

    const auto response = pending_->get();
    pending_.reset();
    RCLCPP_INFO(node_->get_logger(), "Station: %s -> %s",
                response->message.c_str(), response->success ? "SUCCESS" : "FAILURE");
    return response->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

void CheckStation::onHalted()
{
    clearPending();
    RCLCPP_INFO(node_->get_logger(), "Station: halted");
}

void CheckStation::clearPending()
{
    if (pending_) client_->remove_pending_request(*pending_);
    pending_.reset();
}