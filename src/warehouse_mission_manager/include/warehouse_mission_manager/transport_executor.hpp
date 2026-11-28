#pragma once

#include <cstdint>
#include <memory>
#include <unordered_set>
#include <utility>
#include <stdexcept>
#include <string>
#include <vector>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include "move_robot.hpp"
#include "warehouse_mission_manager/battery_leg.hpp"
#include "warehouse_mission_manager/task_manager.hpp"

using namespace std::chrono_literals;
using namespace std;

class TransportExecutor
{
public:
    TransportExecutor(rclcpp::Node::SharedPtr node, const StationCatalog& catalog)
        : node_(node), catalog_(catalog), battery_(node)
    {
        node_->declare_parameter<string>("navigation_action","/navigate_to_pose");
        node_->declare_parameter<int>("navigation_timeout", 60);
        board_->set("home_x", catalog_.home.x);
        board_->set("home_y", catalog_.home.y);
        BT::BehaviorTreeFactory factory;
        factory.registerBuilder<BatteryLeg>("BatteryLeg",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                auto leg = std::make_unique<BatteryLeg>(name, config, battery_,
                    [this]() { return navigationSettled(); });
                legs_.push_back(leg.get());
                return leg;
            });
        factory.registerBuilder<MoveRobot>("MoveRobot",
            [this](const std::string& name,
                   const BT::NodeConfiguration& config) {
                auto move = std::make_unique<MoveRobot>(name, config, node_);
                moves_.push_back(move.get());
                return move;
            });

        // 每段路的 ClaimRetry 都有独立 UID；子树被暂停后，这张单仍记得用过的重试。
        factory.registerSimpleCondition("ClaimRetry", [this](BT::TreeNode& node) {
            const bool first_claim = retried_legs_.insert(node.UID()).second;
            return first_claim ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        });

        factory.registerSimpleAction("SimLoad", [this](BT::TreeNode&) {
            RCLCPP_INFO(node_->get_logger(), "[%s] SIM LOAD at %s",
                        task_.id.c_str(), task_.pickup.c_str());

            step_ = "GO_DROPOFF";
            return BT::NodeStatus::SUCCESS;
        });

        factory.registerSimpleAction("SimUnload", [this](BT::TreeNode&) {
            RCLCPP_INFO(node_->get_logger(), "[%s] SIM UNLOAD at %s",
                        task_.id.c_str(), task_.dropoff.c_str());

            delivered_ = true;
            step_ = "RETURN_HOME";
            return BT::NodeStatus::SUCCESS;
        });
        
        // 行为树走到 ReportDone 时，执行这里的代码。
        factory.registerSimpleAction("ReportDone", [this](BT::TreeNode&) {
            // task_.id 是当前这张搬运单的编号。
            RCLCPP_INFO(node_->get_logger(), "[%s] TRANSPORT DONE", task_.id.c_str());

            // 这项动作已完成，向行为树返回成功。
            return BT::NodeStatus::SUCCESS;
        });
        const auto share = ament_index_cpp::get_package_share_directory("warehouse_mission_manager");
        tree_ = factory.createTreeFromFile(share + "/trees/transport_tree.xml", board_);
    }

    void start(const TransportTask& task)
    {
        if (tree_status_ == BT::NodeStatus::RUNNING || !navigationSettled()) {
            throw std::logic_error("Previous transport task is still active");
        }

        tree_.haltTree();
        retried_legs_.clear();
        task_ = task;

        writeStation("pickup", task.pickup);
        writeStation("dropoff", task.dropoff);

        delivered_ = false;
        paused_ = false;
        step_ = "GO_PICKUP";
        tree_status_ = BT::NodeStatus::RUNNING;

        RCLCPP_INFO(node_->get_logger(), "[%s] START %s -> %s",
                    task.id.c_str(), task.pickup.c_str(),
                    task.dropoff.c_str());
    }
    
    void haltForCancel()
    {
        const bool carrying = step_ == "GO_DROPOFF" && !delivered_;
        const bool charging =
            battery_.step == "CHARGING" ||
            battery_.step == "CHECK_CHARGER";

        if (carrying || charging) {
            battery_.locked = true;
        }

        tree_.haltTree();
        tree_status_ = BT::NodeStatus::IDLE;
        paused_ = false;
    }

    std::pair<bool, const char*> setPaused(bool pause)
    {
        if (tree_status_ != BT::NodeStatus::RUNNING) return {false, "TASK_FINISHING"};
        if (pause == paused_) return {true, controlState()};
        if (!pause && !navigationSettled()) return {false, "PAUSING"};

        if (pause) {
            pause_started_ = std::chrono::steady_clock::now();
            if (!navigationSettled()) {
                // 只中断正在走的路；上层 Sequence 仍记得这张单做到哪一步。
                for (auto* leg : legs_) {
                    if (leg->status() == BT::NodeStatus::RUNNING) leg->haltChildren();
                }
            }
        }
        paused_ = pause;
        return {true, controlState()};
    }

    const char* controlState() const
    {
        if (!paused_) return "RUNNING";
        return navigationSettled() ? "PAUSED" : "PAUSING";
    }

    BT::NodeStatus tick()
    {
        if (paused_) return BT::NodeStatus::RUNNING;
        if (tree_status_ == BT::NodeStatus::RUNNING) {
            tree_status_ = tree_.tickRoot();
            if (tree_status_ == BT::NodeStatus::FAILURE && step_ == "GO_DROPOFF" && !delivered_) {
                battery_.locked = true;  // 车上还有上一单的货，等待人工核对。
            }

            if (tree_status_ != BT::NodeStatus::RUNNING && !navigationSettled()) {
                navigation_stop_started_ = std::chrono::steady_clock::now();
                RCLCPP_WARN(node_->get_logger(),"[%s] %s: waiting for Nav2 final result",task_.id.c_str(), step_.c_str());
            }
        }

        // 树可能已经因超时而失败，但 Nav2 还在处理取消请求。
        // 等旧导航确认结束，才能把执行位置交给下一单。
        if (tree_status_ != BT::NodeStatus::RUNNING &&
            !navigationSettled()) {
            return BT::NodeStatus::RUNNING;
        }

        return tree_status_;
    }

    std::string step() const
    {
        // 导航超时后，等待旧目标结束已经超过三秒。
        if (tree_status_ == BT::NodeStatus::FAILURE &&
            !navigationSettled() &&
            std::chrono::steady_clock::now() - navigation_stop_started_ >= 3s) {
            return "CHECK_NAV_STOP";
        }

        // 用户暂停任务时，也检查等待导航结束的时间。
        if (paused_ && !navigationSettled() &&
            std::chrono::steady_clock::now() - pause_started_ >= 3s) {
            return "CHECK_NAV_STOP";
        }

        return battery_.step.empty() ? step_ : battery_.step;
    }

    bool delivered() const { return delivered_; }

    // 查询车辆是否因货物或设备状态而等待核对。
    bool requiresRobotCheck() const
    {
        return battery_.locked;
    }

    // 操作人员核对完成后，解除执行器里的等待标志。
    void confirmRobotChecked()
    {
        battery_.locked = false;
        battery_.step.clear();
    }

    bool navigationSettled() const
    {
        for (const auto* move : moves_) {
            if (!move->taskFinished()) return false;
        }
        return true;
    }

private:
    void writeStation(const std::string& role, const std::string& station)
    {
        const auto& point = catalog_.stations.at(station);
        board_->set(role + "_x", point.x);
        board_->set(role + "_y", point.y);
    }

    rclcpp::Node::SharedPtr node_;
    const StationCatalog& catalog_;
    SimBattery battery_;
    BT::Blackboard::Ptr board_ = BT::Blackboard::create();
    std::vector<MoveRobot*> moves_;
    std::vector<BatteryLeg*> legs_;
    bool paused_ = false;
    std::chrono::steady_clock::time_point pause_started_;
    std::chrono::steady_clock::time_point navigation_stop_started_{};// 记录开始等待旧导航结束的时刻。
    std::unordered_set<std::uint16_t> retried_legs_;
    TransportTask task_;
    std::string step_;
    bool delivered_ = false;
    BT::NodeStatus tree_status_ = BT::NodeStatus::IDLE;
    BT::Tree tree_;
};