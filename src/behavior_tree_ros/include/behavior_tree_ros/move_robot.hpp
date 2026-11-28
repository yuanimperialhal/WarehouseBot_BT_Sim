#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <behaviortree_cpp_v3/action_node.h>


class MoveRobot : public BT::StatefulActionNode
{
public:
    using Navigate = nav2_msgs::action::NavigateToPose;
    using Client = rclcpp_action::Client<Navigate>;
    using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
    using Clock = std::chrono::steady_clock;

    MoveRobot(const std::string& name, const BT::NodeConfiguration& config,
              rclcpp::Node::SharedPtr node);

    static BT::PortsList providedPorts();
    bool taskFinished() const;

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    struct State {
        BT::NodeStatus status = BT::NodeStatus::RUNNING;
        GoalHandle::WeakPtr handle;
        bool stopped = false;
        bool cancel_sent = false;
        bool finished = false;
        bool aborted = false;
    };

    static void requestCancel(std::shared_ptr<State> state, Client::SharedPtr client,
                              rclcpp::Logger logger);

    rclcpp::Node::SharedPtr node_;
    Client::SharedPtr client_;
    std::shared_ptr<State> state_;
    Clock::time_point deadline_;
};