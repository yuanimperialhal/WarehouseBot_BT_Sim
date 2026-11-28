#pragma once

#include <chrono>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp_v3/decorator_node.h>

class TraceTask : public BT::DecoratorNode
{
public:
    TraceTask(const std::string& name, const BT::NodeConfiguration& config,rclcpp::Logger logger) : BT::DecoratorNode(name, config), logger_(logger) {}
    static BT::PortsList providedPorts() { return {}; }

    void halt() override
    {
        if (active_) {
            printResult("HALTED");
            active_ = false;
        }
        BT::DecoratorNode::halt();
        resetStatus();
    }

private:
    using Clock = std::chrono::steady_clock;
    BT::NodeStatus tick() override
    {
        if (!active_) {
            started_ = Clock::now();
            active_ = true;
            RCLCPP_INFO(logger_, "Trace[%s]: START", name().c_str());
        }

        setStatus(BT::NodeStatus::RUNNING);
        const auto result = child_node_->executeTick();

        if (result == BT::NodeStatus::RUNNING) return result;
        if (result != BT::NodeStatus::SUCCESS && result != BT::NodeStatus::FAILURE) {
            throw BT::LogicError("TraceTask child returned IDLE");
        }

        printResult(BT::toStr(result));
        active_ = false;
        return result;
    }

    void printResult(const std::string& result)
    {
        const double elapsed =
            std::chrono::duration<double>(Clock::now() - started_).count();

        RCLCPP_INFO(logger_, "Trace[%s]: %s, elapsed=%.2f s",
                    name().c_str(), result.c_str(), elapsed);
    }

    rclcpp::Logger logger_;
    Clock::time_point started_;
    bool active_ = false;
};
