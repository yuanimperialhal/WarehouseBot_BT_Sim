#pragma once

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include "check_station.hpp"
#include "mission_report.hpp"
#include "move_robot.hpp"
#include "take_photo.hpp"
#include "trace_task.hpp"
#include "warehouse_mission_manager/task_manager.hpp"
#include "warehouse_mission_manager/station_catalog.hpp"

namespace inspection_detail {

// Reuse one fixed InspectPoint subtree for each configured visit. Coordinates
// and photo outputs cross explicit blackboard remappings; names never become XML.
class ForEachInspectionPoint : public BT::DecoratorNode
{
public:
    using Visit = std::function<void(std::size_t)>;
    ForEachInspectionPoint(const std::string& name, const BT::NodeConfiguration& config,
                           std::size_t size, Visit begin, Visit complete)
        : BT::DecoratorNode(name, config), size_(size),
          begin_(std::move(begin)), complete_(std::move(complete)) {}
    static BT::PortsList providedPorts() { return {}; }

    void halt() override
    {
        BT::DecoratorNode::halt();
        resetStatus();
        index_ = 0;
        started_ = false;
    }

private:
    BT::NodeStatus tick() override
    {
        if (status() == BT::NodeStatus::IDLE) {
            index_ = 0;
            started_ = false;
        }
        setStatus(BT::NodeStatus::RUNNING);
        if (index_ >= size_) return BT::NodeStatus::SUCCESS;
        if (!started_) {
            begin_(index_);
            started_ = true;
        }
        const auto result = child_node_->executeTick();
        if (result == BT::NodeStatus::RUNNING) return result;
        if (result == BT::NodeStatus::FAILURE) {
            resetChild();
            return result;
        }
        if (result != BT::NodeStatus::SUCCESS) throw BT::LogicError("Inspection point returned IDLE");
        complete_(index_);
        resetChild();
        ++index_;
        started_ = false;
        // Yield between visits so the original ReactiveSequence battery guard
        // runs again before the next station starts, including repeated points.
        return index_ == size_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
    }

    std::size_t size_, index_ = 0;
    Visit begin_, complete_;
    bool started_ = false;
};

}  // namespace inspection_detail

// The original Stage 3 inspection host, driven by the Stage 5 task scheduler.
// Each configured visit runs the Stage 3 navigation and camera actions.
class InspectionExecutor
{
public:
    InspectionExecutor(rclcpp::Node::SharedPtr node, const StationCatalog& catalog)
        : node_(std::move(node)), catalog_(catalog)
    {
        using namespace std::chrono_literals;
        battery_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
            "/battery_percent", 10, [this](std_msgs::msg::Float32::SharedPtr message) {
                battery_percent_ = message->data;
                battery_time_ = Clock::now();
                battery_received_ = true;
            });

        BT::BehaviorTreeFactory factory;
        factory.registerBuilder<TraceTask>("TraceTask",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                return std::make_unique<TraceTask>(name, config, node_->get_logger());
            });
        factory.registerSimpleCondition("CheckBattery", [this](BT::TreeNode&) {
            if (Clock::now() - battery_time_ > 3s) {
                RCLCPP_WARN(node_->get_logger(), "Battery data stale -> FAILURE");
                return BT::NodeStatus::FAILURE;
            }
            if (!std::isfinite(battery_percent_) || battery_percent_ < 0.0F || battery_percent_ > 100.0F) {
                RCLCPP_WARN(node_->get_logger(), "Invalid battery value -> FAILURE");
                return BT::NodeStatus::FAILURE;
            }
            const bool enough = battery_percent_ >= 20.0F;
            RCLCPP_INFO(node_->get_logger(), "Battery: %.1f%% -> %s", battery_percent_, enough ? "OK" : "LOW");
            return enough ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        });
        factory.registerBuilder<CheckStation>("CheckStation",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                return std::make_unique<CheckStation>(name, config, node_);
            });
        factory.registerBuilder<TakePhoto>("TakePhoto",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                return std::make_unique<TakePhoto>(name, config, node_);
            });
        factory.registerBuilder<MoveRobot>("MoveRobot",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                auto action = std::make_unique<MoveRobot>(name, config, node_);
                move_actions_.push_back(action.get());
                return action;
            });

        factory.registerBuilder<inspection_detail::ForEachInspectionPoint>("ForEachInspectionPoint",
            [this](const std::string& name, const BT::NodeConfiguration& config) {
                return std::make_unique<inspection_detail::ForEachInspectionPoint>(
                    name, config, catalog_.route.size(),
                    [this](std::size_t index) { beginVisit(index); },
                    [this](std::size_t index) { completeVisit(index); });
            });

        board_->set("home_x", catalog_.home.x);
        board_->set("home_y", catalog_.home.y);
        photo_directory_ = photoParameter("photo_directory", "/tmp/bt_inspection");
        if (photo_directory_.empty()) throw std::invalid_argument("photo_directory must not be empty");
        const auto& overrides = node_->get_node_parameters_interface()->get_parameter_overrides();
        legacy_a_override_ = node_->has_parameter("photo_a_directory") || overrides.count("photo_a_directory");
        legacy_b_override_ = node_->has_parameter("photo_b_directory") || overrides.count("photo_b_directory");
        legacy_a_directory_ = photoParameter("photo_a_directory", (std::filesystem::path(photo_directory_) / "A").string());
        legacy_b_directory_ = photoParameter("photo_b_directory", (std::filesystem::path(photo_directory_) / "B").string());
        report_directory_ = photoParameter("report_directory", "reports");
        board_->set("photo_A", std::string{});
        board_->set("photo_B", std::string{});
        board_->set("point_photo", std::string{});
        photos_.assign(catalog_.route.size(), std::string{});
        const auto xml = ament_index_cpp::get_package_share_directory("warehouse_mission_manager") + "/trees/inspection_route.xml";
        tree_ = factory.createTreeFromFile(xml, board_);
    }

    void start(const TransportTask& task)
    {
        if (active_ || !navigationSettled()) {
            throw std::logic_error("Previous inspection task is still active");
        }
        tree_.haltTree();
        board_->set("photo_A", std::string{});
        board_->set("photo_B", std::string{});
        board_->set("point_photo", std::string{});
        photos_.assign(catalog_.route.size(), std::string{});
        current_visit_ = 0;
        task_id_ = task.id;
        report_path_.clear();
        report_error_.clear();
        report_written_ = false;
        canceled_ = false;
        active_ = true;
        status_ = BT::NodeStatus::RUNNING;
        step_ = "GO_INSPECTION_" + catalog_.route.front();
        started_ = Clock::now();
        RCLCPP_INFO(node_->get_logger(), "[%s] INSPECTION START visits=%zu -> HOME", task_id_.c_str(), catalog_.route.size());
    }

    BT::NodeStatus tick()
    {
        using namespace std::chrono_literals;
        if (canceled_) return BT::NodeStatus::FAILURE;
        if (!active_) return status_;
        if (!battery_received_) {
            step_ = "WAITING_FOR_BATTERY";
            RCLCPP_INFO_ONCE(node_->get_logger(), "Waiting for battery...");
            return BT::NodeStatus::RUNNING;
        }
        if (status_ == BT::NodeStatus::RUNNING) {
            status_ = tree_.tickRoot();
            updateStep();
            if (status_ != BT::NodeStatus::RUNNING && !navigationSettled()) {
                stop_started_ = Clock::now();
                RCLCPP_WARN(node_->get_logger(), "[%s] Inspection ended; waiting for navigation final result",
                            task_id_.c_str());
            }
        }
        if (status_ == BT::NodeStatus::RUNNING) return status_;
        // The old /start_inspection service refused another task while any
        // navigation was unfinished. Keep that same boundary for shared dispatch.
        if (!navigationSettled()) return BT::NodeStatus::RUNNING;
        if (!report_written_) {
            report_written_ = true;
            try {
                report_path_ = saveRouteMissionReport(status_, task_id_, catalog_.route, photos_, report_directory_);
                RCLCPP_INFO(node_->get_logger(), "[%s] Report: saved %s", task_id_.c_str(), report_path_.c_str());
            } catch (const std::exception& error) {
                report_error_ = error.what();
                status_ = BT::NodeStatus::FAILURE;
                step_ = "REPORT_SAVE_FAILED";
                RCLCPP_ERROR(node_->get_logger(), "[%s] Report: save failed: %s",
                             task_id_.c_str(), report_error_.c_str());
            }
            const double elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
            RCLCPP_INFO(node_->get_logger(), "[%s] Inspection finished: %s, elapsed=%.2f s",
                        task_id_.c_str(), BT::toStr(status_).c_str(), elapsed);
        }
        active_ = false;
        return status_;
    }

    void haltForCancel()
    {
        // Original MoveRobot/TakePhoto/CheckStation halt handlers perform their
        // own cleanup. The center must still wait for navigationSettled().
        tree_.haltTree();
        canceled_ = true;
        active_ = false;
        status_ = BT::NodeStatus::IDLE;
        RCLCPP_INFO(node_->get_logger(), "[%s] INSPECTION HALTED", task_id_.c_str());
    }

    bool navigationSettled() const
    {
        for (const auto* action : move_actions_) {
            if (!action->taskFinished()) return false;
        }
        return true;
    }

    std::string step() const
    {
        using namespace std::chrono_literals;
        if (active_ && status_ != BT::NodeStatus::RUNNING && !navigationSettled() &&
            Clock::now() - stop_started_ >= 3s) return "CHECK_NAV_STOP";
        return step_;
    }

    const std::string& reportPath() const { return report_path_; }
    const std::string& reportError() const { return report_error_; }

    // One slot per configured visit, preserving repeated stations and partial
    // results. Legacy A/B keys refer to the last successful visit to that name.
    std::vector<std::string> photoPaths() const
    {
        return photos_;
    }
    std::vector<std::string> legacyPhotoPaths() const
    {
        return {board_->get<std::string>("photo_A"), board_->get<std::string>("photo_B")};
    }
    const std::vector<std::string>& routeStations() const { return catalog_.route; }

private:
    using Clock = std::chrono::steady_clock;

    std::string photoParameter(const std::string& name, const std::string& fallback)
    {
        if (!node_->has_parameter(name)) return node_->declare_parameter<std::string>(name, fallback);
        return node_->get_parameter(name).as_string();
    }

    void beginVisit(std::size_t index)
    {
        current_visit_ = index;
        const auto& name = catalog_.route.at(index);
        const auto& point = catalog_.stations.at(name);
        board_->set("point_x", point.x);
        board_->set("point_y", point.y);
        board_->set("point_photo", std::string{});
        std::string directory = (std::filesystem::path(photo_directory_) / name).string();
        if (name == "A" && legacy_a_override_) directory = legacy_a_directory_;
        if (name == "B" && legacy_b_override_) directory = legacy_b_directory_;
        board_->set("point_photo_directory", directory);
        step_ = "GO_INSPECTION_" + name;
        RCLCPP_INFO(node_->get_logger(), "[%s] INSPECTION VISIT index=%zu station=%s",
                    task_id_.c_str(), index, name.c_str());
    }

    void completeVisit(std::size_t index)
    {
        const auto path = board_->get<std::string>("point_photo");
        photos_.at(index) = path;
        const auto& name = catalog_.route.at(index);
        if (name == "A" || name == "B") board_->set("photo_" + name, path);
    }

    void updateStep()
    {
        const auto& station = catalog_.route.at(current_visit_);
        for (const auto& node : tree_.nodes) {
            if (node->status() != BT::NodeStatus::RUNNING) continue;
            if (node->name() == "ReturnHome" || node->name() == "ReturnAfterPhotoFailure") {
                step_ = "RETURN_HOME";
                return;
            }
            if (dynamic_cast<const TakePhoto*>(node.get())) {
                step_ = "PHOTO_" + station;
                return;
            }
            if (dynamic_cast<const MoveRobot*>(node.get())) {
                step_ = "GO_INSPECTION_" + station;
                return;
            }
            if (dynamic_cast<const CheckStation*>(node.get())) {
                step_ = "CHECK_STATION";
                return;
            }
        }
    }

    rclcpp::Node::SharedPtr node_;
    const StationCatalog& catalog_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_sub_;
    bool battery_received_ = false;
    float battery_percent_ = 0.0F;
    Clock::time_point battery_time_ = Clock::now();
    BT::Blackboard::Ptr board_ = BT::Blackboard::create();
    std::vector<MoveRobot*> move_actions_;
    BT::Tree tree_;
    std::string task_id_, step_, report_directory_, report_path_, report_error_;
    std::string photo_directory_, legacy_a_directory_, legacy_b_directory_;
    std::vector<std::string> photos_;
    std::size_t current_visit_ = 0;
    bool legacy_a_override_ = false, legacy_b_override_ = false;
    Clock::time_point started_{}, stop_started_{};
    bool active_ = false, canceled_ = false, report_written_ = false;
    BT::NodeStatus status_ = BT::NodeStatus::IDLE;
};
