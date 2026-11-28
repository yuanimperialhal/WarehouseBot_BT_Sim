#pragma once
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <string>
#include <utility>
#include <vector>
#include <behaviortree_cpp_v3/control_node.h>
#include <rclcpp/parameter_client.hpp>
#include <std_msgs/msg/float32.hpp>

class SimBattery {
    using Clock = std::chrono::steady_clock;
    using Results = std::vector<rcl_interfaces::msg::SetParametersResult>;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_;
    rclcpp::AsyncParametersClient charger_;
    Clock::time_point last_{}, deadline_{};
    std::shared_future<Results> reply_;
    unsigned long samples_ = 0, after_ack_ = 0;
    bool accepted_ = false;
public:
    float percent = 0;
    std::string step;
    bool locked = false;

    explicit SimBattery(rclcpp::Node::SharedPtr node) : charger_(node, "/mock_station") {
        sub_ = node->create_subscription<std_msgs::msg::Float32>("/battery_percent", 10,
            [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
                percent = msg->data;
                last_ = Clock::now();
                ++samples_;
            });
    }
    bool fresh() const {
        return samples_ && Clock::now() - last_ <= std::chrono::seconds(3)
               && std::isfinite(percent) && percent >= 0 && percent <= 100;
    }
    void atHome() {
        reply_ = {};
        accepted_ = false;
        deadline_ = Clock::now() + std::chrono::seconds(3);
    }
    BT::NodeStatus charge() {
        using S = BT::NodeStatus;
        step = Clock::now() < deadline_ ? "CHARGING" : "CHECK_CHARGER";
        if (accepted_)
            return samples_ > after_ack_ && fresh() && percent == 100 ? S::SUCCESS : S::RUNNING;
        if (!reply_.valid()) {
            if (charger_.service_is_ready())
                reply_ = charger_.set_parameters({rclcpp::Parameter("battery_percent", 100.0)});
        } else if (reply_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            const auto result = reply_.get();
            if (result.size() != 1 || !result.front().successful) return S::FAILURE;
            accepted_ = true;
            after_ack_ = samples_;
        }
        return S::RUNNING;
    }
};

class BatteryLeg : public BT::ControlNode {
    using S = BT::NodeStatus;
    using Clock = std::chrono::steady_clock;
    enum Phase { Drive, Dock, Charge };
    Phase phase_ = Drive;
    SimBattery& battery_;
    std::function<bool()> stopped_;
    bool waiting_ = false, used_charge_ = false;
    Clock::time_point stop_at_{};

    void stopMoving() {
        if (!waiting_) stop_at_ = Clock::now();
        haltChildren();
        waiting_ = true;
    }
    S finish(S result) {
        if (result != S::RUNNING) haltChildren();
        return result;
    }
    S fail(const char* reason) {
        haltChildren();
        battery_.step = reason;
        battery_.locked = true;
        return S::FAILURE;
    }
public:
    BatteryLeg(const std::string& name, const BT::NodeConfiguration& config,
               SimBattery& battery, std::function<bool()> stopped)
        : ControlNode(name, config), battery_(battery), stopped_(std::move(stopped)) {}
    static BT::PortsList providedPorts() { return {BT::InputPort<bool>("is_home")}; }

    S tick() override {
        if (status() == S::IDLE) {
            phase_ = Drive;
            waiting_ = used_charge_ = false;
        }
        setStatus(S::RUNNING);
        if (battery_.locked) { battery_.step = "CHECK_ROBOT"; return S::RUNNING; }
        if (phase_ != Charge && !battery_.fresh()) {
            stopMoving();
            battery_.step = "CHECK_BATTERY";
            return S::RUNNING;
        }
        if (phase_ == Drive && battery_.percent < 20) {
            stopMoving();
            if (used_charge_) return fail("LOW_BATTERY_AGAIN");
            used_charge_ = true;
            phase_ = Dock;
        }
        if (waiting_ && !stopped_()) {
            battery_.step = Clock::now() - stop_at_ < std::chrono::seconds(3)
                            ? "WAIT_NAV_STOP" : "CHECK_NAV_STOP";
            return S::RUNNING;
        }
        waiting_ = false;
        if (phase_ == Drive) {
            battery_.step.clear();
            return finish(children_nodes_.at(0)->executeTick());
        }
        if (phase_ == Dock) {
            battery_.step = "LOW_BATTERY_HOME";
            const auto result = children_nodes_.at(1)->executeTick();
            if (result == S::FAILURE) return fail("LOW_BATTERY_HOME_FAILED");
            if (result == S::SUCCESS) { battery_.atHome(); phase_ = Charge; }
            return S::RUNNING;
        }
        const auto result = battery_.charge();
        if (result == S::FAILURE) return fail("CHARGE_REFUSED");
        if (result == S::RUNNING) return result;
        battery_.step.clear();
        phase_ = Drive;
        return finish(getInput<bool>("is_home").value() ? S::SUCCESS : S::RUNNING);
    }
};
