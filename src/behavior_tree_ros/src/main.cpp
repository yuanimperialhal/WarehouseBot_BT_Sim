#include <chrono>
#include <cmath>
#include <csignal>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>
#include <exception>

#include "trace_task.hpp"
#include "mission_report.hpp"
#include "move_robot.hpp"
#include "check_station.hpp"
#include "take_photo.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

using namespace std;
using namespace std::chrono_literals;

// Ctrl+C 只通知主循环退出，主循环还要收尾导航任务。
volatile std::sig_atomic_t stop_requested = 0;
void requestStop(int) { stop_requested = 1; }

/*
- rclcpp：创建 ROS 节点、订阅消息、使用定时器。
- rclcpp_action：发送导航任务，接收进度、结果，取消任务。
- bt_factory：注册行为树节点、读取 XML、创建行为树。
- chrono_literals：让你能写 3s、500ms，分别表示 3 秒和 500 毫秒。
    requestStop() 暂时理解成：按下 Ctrl+C 时，举起一面“准备退出”的旗子。
    真正的收尾放在 main() 最后。
*/
// 站点检查：发一次请求，在后续 tick 中取结果。

// class CheckStation : public BT::StatefulActionNode
// {
// public:
//     using Trigger = std_srvs::srv::Trigger;
//     using Client = rclcpp::Client<Trigger>;
//     using Clock = chrono::steady_clock;

//     CheckStation(const string& name, const BT::NodeConfiguration& config, rclcpp::Node::SharedPtr node)
//         : BT::StatefulActionNode(name, config), node_(node)
//     {
//         client_ = node_->create_client<Trigger>("/check_station");
//     }

//     static BT::PortsList providedPorts() { return {BT::InputPort<double>("x"), BT::InputPort<double>("y")}; }

//     BT::NodeStatus onStart() override
//     {
//         clearPending();
//         deadline_ = Clock::now() + 3s;
//         RCLCPP_INFO(node_->get_logger(), "Station: checking...");
//         return onRunning();
//     }

//     BT::NodeStatus onRunning() override
//     {
//         if (Clock::now() >= deadline_) {
//             RCLCPP_WARN(node_->get_logger(), "Station: %s -> FAILURE", pending_ ? "response timeout" : "service unavailable");
//             clearPending();
//             return BT::NodeStatus::FAILURE;
//         }

//         if (!pending_) {
//             if (!client_->service_is_ready()) return BT::NodeStatus::RUNNING;
//             pending_.emplace(client_->async_send_request(make_shared<Trigger::Request>()));
//             RCLCPP_INFO(node_->get_logger(), "Station: request sent -> RUNNING");
//             return BT::NodeStatus::RUNNING;
//         }

//         // 只查看结果有没有到，不停在这里等。
//         if (pending_->wait_for(0s) != future_status::ready) return BT::NodeStatus::RUNNING;

//         const auto response = pending_->get();
//         pending_.reset();
//         RCLCPP_INFO(node_->get_logger(), "Station: %s -> %s", response->message.c_str(), response->success ? "SUCCESS" : "FAILURE");
//         return response->success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
//     }

//     void onHalted() override
//     {
//         clearPending();
//         RCLCPP_INFO(node_->get_logger(), "Station: halted");
//     }

// private:
//     void clearPending()
//     {
//         // 丢弃本地等待记录，不代表取消了服务端的工作。
//         if (pending_) client_->remove_pending_request(*pending_);
//         pending_.reset();
//     }

//     rclcpp::Node::SharedPtr node_;
//     Client::SharedPtr client_;
//     optional<Client::FutureAndRequestId> pending_;
//     Clock::time_point deadline_;
// };

// // 导航动作：发送目标，接收反馈与结果，必要时请求取消。
// class MoveRobot : public BT::StatefulActionNode
// {
// public:
//     using Navigate = nav2_msgs::action::NavigateToPose;
//     using Client = rclcpp_action::Client<Navigate>;
//     using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
//     using Clock = chrono::steady_clock;

//     MoveRobot(const string& name, const BT::NodeConfiguration& config, rclcpp::Node::SharedPtr node)
//         : BT::StatefulActionNode(name, config), node_(node)
//     {
//         const auto action_name = node_->get_parameter("navigation_action").as_string();
//         client_ = rclcpp_action::create_client<Navigate>(node_, action_name);
//     }

//     static BT::PortsList providedPorts() 
//     {
//         return { BT::InputPort<double>("x"), BT::InputPort<double>("y") };
//     }

//     bool taskFinished() const { return !state_ || state_->finished; }

//     BT::NodeStatus onStart() override
//     {
//         state_ = make_shared<State>();
//         const auto timeout = node_->get_parameter("navigation_timeout").as_int();
//         deadline_ = Clock::now() + chrono::seconds(timeout);

//         if (!client_->action_server_is_ready()) {
//             state_->finished = true;
//             RCLCPP_WARN(node_->get_logger(), "Move: navigation server unavailable");
//             return BT::NodeStatus::FAILURE;
//         }

//         // 回调拿到本次任务的记录，后续消息都写入这份记录。
//         auto state = state_;
//         auto logger = node_->get_logger();
//         weak_ptr<Client> weak_client = client_;
//         Client::SendGoalOptions options;

//         // ① 接单回复：接受目标后，仍然是 RUNNING。
//         options.goal_response_callback = [state, logger, weak_client](GoalHandle::SharedPtr handle) {
//             state->handle = handle;
//             if (!handle) {
//                 state->finished = true;
//                 state->status = BT::NodeStatus::FAILURE;
//                 RCLCPP_WARN(logger, "Move: goal rejected");
//                 return;
//             }
//             RCLCPP_INFO(logger, "Move: goal accepted");

//             // 发出目标后立刻按 Ctrl+C，接单回复可能此时才到。
//             if (state->stopped) {
//                 if (auto client = weak_client.lock()) requestCancel(state, client, logger);
//             }
//         };

//         // ② 进度反馈：打印剩余距离。
//         options.feedback_callback = [state, logger](GoalHandle::SharedPtr, const shared_ptr<const Navigate::Feedback> feedback) {
//             if (!state->stopped) RCLCPP_INFO(logger, "Move: distance remaining = %.1f m", feedback->distance_remaining);
//         };

//         // ③ 最终结果：写入记录，下一次 tick 再交给行为树。
//         options.result_callback = [state, logger](const GoalHandle::WrappedResult& result) {
//             const auto code = result.code;
//             state->finished = code == rclcpp_action::ResultCode::SUCCEEDED
//                            || code == rclcpp_action::ResultCode::ABORTED
//                            || code == rclcpp_action::ResultCode::CANCELED;

//             if (state->stopped) {
//                 const char* outcome = "UNKNOWN";
//                 if (code == rclcpp_action::ResultCode::SUCCEEDED) outcome = "SUCCEEDED";
//                 else if (code == rclcpp_action::ResultCode::ABORTED) outcome = "ABORTED";
//                 else if (code == rclcpp_action::ResultCode::CANCELED) outcome = "CANCELED";
//                 RCLCPP_INFO(logger, "Move: final result after halt = %s", outcome);
//                 return;
//             }

//             const bool success = code == rclcpp_action::ResultCode::SUCCEEDED;
//             state->status = success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
//             RCLCPP_INFO(logger, "Move: result -> %s", success ? "SUCCESS" : "FAILURE");
//         };

//         double x = 0.0, y = 0.0;
//         if (!getInput("x", x) || !getInput("y", y) ||
//             !std::isfinite(x) || !std::isfinite(y)) {
//             state_->finished = true;
//             RCLCPP_ERROR(logger, "Move: invalid x/y -> FAILURE");
//             return BT::NodeStatus::FAILURE;
//         }
//         Navigate::Goal goal;
//         goal.pose.header.frame_id = "map";
//         goal.pose.header.stamp = node_->now();
//         goal.pose.pose.position.x = x;
//         goal.pose.pose.position.y = y;
//         goal.pose.pose.orientation.w = 1.0;

//         client_->async_send_goal(goal, options);
//         RCLCPP_INFO(logger, "Move: goal sent (%g, %g) -> RUNNING", goal.pose.pose.position.x, goal.pose.pose.position.y);
//         return BT::NodeStatus::RUNNING;
//     }

//     BT::NodeStatus onRunning() override
//     {
//         if (state_->status != BT::NodeStatus::RUNNING) return state_->status;

//         if (Clock::now() >= deadline_) {
//             RCLCPP_WARN(node_->get_logger(), "Move: timeout -> FAILURE");
//             onHalted();
//             return BT::NodeStatus::FAILURE;
//         }
//         return BT::NodeStatus::RUNNING;
//     }

//     void onHalted() override
//     {
//         if (!state_ || state_->stopped) return;
//         state_->stopped = true;
//         RCLCPP_INFO(node_->get_logger(), "Move: halted");
//         requestCancel(state_, client_, node_->get_logger());
//     }

// private:
//     struct State {
//         BT::NodeStatus status = BT::NodeStatus::RUNNING; // 交给行为树的结果
//         GoalHandle::WeakPtr handle;                     // 本次目标的凭据
//         bool stopped = false;                          // 行为树是否已中断动作
//         bool cancel_sent = false;                      // 是否已发送取消请求
//         bool finished = false;                         // 是否确认远端任务结束
//     };

//     static void requestCancel(shared_ptr<State> state, Client::SharedPtr client, rclcpp::Logger logger)
//     {
//         if (state->cancel_sent || state->finished || !rclcpp::ok()) return;
//         auto handle = state->handle.lock();
//         if (!handle) return;

//         state->cancel_sent = true;
//         RCLCPP_INFO(logger, "Move: cancel requested");

//         client->async_cancel_goal(handle, [state, logger](Client::CancelResponse::SharedPtr response) {
//             if (state->finished) return;

//             const bool accepted = response->return_code == Client::CancelResponse::ERROR_NONE
//                                && !response->goals_canceling.empty();

//             if (accepted) RCLCPP_INFO(logger, "Move: cancel accepted; waiting for final result");
//             else RCLCPP_WARN(logger, "Move: cancel rejected; task end not confirmed");
//         });
//     }

//     rclcpp::Node::SharedPtr node_;
//     Client::SharedPtr client_;
//     shared_ptr<State> state_;
//     Clock::time_point deadline_;
// };
int main(int argc, char** argv)
{
    // 一、启动 ROS，接管 Ctrl+C，声明可从命令行指定的参数。
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);
    auto node = make_shared<rclcpp::Node>("behavior_tree_runner");

    node->declare_parameter<string>("navigation_action", "/mock_navigate_to_pose");
    node->declare_parameter<double>("goal_x", 2.0);
    node->declare_parameter<double>("goal_y", 3.0);
    node->declare_parameter<int>("navigation_timeout", 20);

    // 二、订阅电量：收到消息时只保存数据。
    bool battery_received = false;
    float battery_percent = 0.0F;
    auto battery_time = chrono::steady_clock::now();

    auto battery_sub = node->create_subscription<std_msgs::msg::Float32>(
        "/battery_percent", 10, [&](std_msgs::msg::Float32::SharedPtr msg) {
            battery_percent = msg->data;
            battery_time = chrono::steady_clock::now();
            battery_received = true;
        });

    // 三、注册节点：让 XML 中的名字对应到 C++ 实现。
    BT::BehaviorTreeFactory factory;
    vector<MoveRobot*> move_actions;

    factory.registerBuilder<TraceTask>("TraceTask",
        [node](const string& name, const BT::NodeConfiguration& config) {
            return make_unique<TraceTask>(name, config, node->get_logger());
        });

    factory.registerSimpleCondition("CheckBattery", [&](BT::TreeNode&) {
        if (chrono::steady_clock::now() - battery_time > 3s) {
            RCLCPP_WARN(node->get_logger(), "Battery data stale -> FAILURE");
            return BT::NodeStatus::FAILURE;
        }

        if (!std::isfinite(battery_percent) || battery_percent < 0.0F || battery_percent > 100.0F) {
            RCLCPP_WARN(node->get_logger(), "Invalid battery value -> FAILURE");
            return BT::NodeStatus::FAILURE;
        }

        const bool enough = battery_percent >= 20.0F;
        RCLCPP_INFO(node->get_logger(), "Battery: %.1f%% -> %s", battery_percent, enough ? "OK" : "LOW");
        return enough ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });

    factory.registerBuilder<CheckStation>("CheckStation", [node](const string& name, const BT::NodeConfiguration& config) {
        return make_unique<CheckStation>(name, config, node);
    });

    factory.registerBuilder<TakePhoto>("TakePhoto", [node](const string& name, const BT::NodeConfiguration& config) {
        return make_unique<TakePhoto>(name, config, node);
    });

    factory.registerBuilder<MoveRobot>("MoveRobot", [node, &move_actions](const string& name, const BT::NodeConfiguration& config) {
        auto action = make_unique<MoveRobot>(name, config, node);
        move_actions.push_back(action.get());
        return action;
    });

    // 四、读取 XML，按其中的顺序组装行为树。
    const auto xml_path = ament_index_cpp::get_package_share_directory("behavior_tree_ros") + "/main_tree.xml";

    auto blackboard = BT::Blackboard::create();
    // 迁移适配：只把原 XML 常量接到 YAML，执行流程不变。
    blackboard->set("station_a_x", node->declare_parameter<double>("station_a_x", 1.5));
    blackboard->set("station_a_y", node->declare_parameter<double>("station_a_y", -0.55));
    blackboard->set("station_b_x", node->declare_parameter<double>("station_b_x", -1.0));
    blackboard->set("station_b_y", node->declare_parameter<double>("station_b_y", -0.5));
    blackboard->set("home_x", node->declare_parameter<double>("home_x", -2.0));
    blackboard->set("home_y", node->declare_parameter<double>("home_y", -0.5));
    blackboard->set("photo_a_directory", node->declare_parameter<string>("photo_a_directory", "/tmp/bt_inspection/A"));
    blackboard->set("photo_b_directory", node->declare_parameter<string>("photo_b_directory", "/tmp/bt_inspection/B"));
    const auto report_directory = node->declare_parameter<string>("report_directory", "reports");
    blackboard->set("photo_A", std::string{});
    blackboard->set("photo_B", std::string{});

    auto tree = factory.createTreeFromFile(xml_path, blackboard);
    bool mission_running = false;
    string last_result = "IDLE";
    unsigned int mission_id = 0;
    auto mission_started = chrono::steady_clock::now();
    
    // 五、每 500ms 推进一次树，任务结束后停止推进。
    rclcpp::TimerBase::SharedPtr timer;
    timer = node->create_wall_timer(500ms, [&] {
        if (!mission_running) return;
        if (!battery_received) {
            RCLCPP_INFO_ONCE(node->get_logger(), "Waiting for battery...");
            return;
        }

        const auto status = tree.tickRoot();
        RCLCPP_INFO(node->get_logger(), "Tree status: %s", BT::toStr(status).c_str());

        if (status == BT::NodeStatus::SUCCESS || status == BT::NodeStatus::FAILURE) {
            const double elapsed = chrono::duration<double>(chrono::steady_clock::now() - mission_started).count();

            RCLCPP_INFO(node->get_logger(),"Mission %u finished: %s, elapsed=%.2f s",mission_id, BT::toStr(status).c_str(), elapsed);

            last_result = BT::toStr(status);
            mission_running = false;

            try {
                const auto path = saveMissionReport(status, blackboard, report_directory);
                RCLCPP_INFO(node->get_logger(), "Report: saved %s", path.c_str());
            }
            catch (const std::exception& error) {
                RCLCPP_ERROR(node->get_logger(), "Report: save failed: %s", error.what());
            }

            RCLCPP_INFO(node->get_logger(), "Tree finished; press Ctrl+C to exit.");

        }
    });

    using Trigger = std_srvs::srv::Trigger;

    auto startInspection=[&](Trigger::Request::SharedPtr request,Trigger::Response::SharedPtr response)
    {
        response->success = false;
        // 正在执行或退出，就拒绝新任务。
        if(mission_running || stop_requested)
        {
            response->message = "Mission running or shutdown requested";
            return;
        }

        // 等上一次导航确认结束。
        for(auto action : move_actions)
        {
            if(!action->taskFinished())
            {
                response->message = "Previous navigation task not finished";
                return;
            }
        }

        // 准备从头执行一次巡检。
        tree.haltTree();
        blackboard->set("photo_A", std::string{});
        blackboard->set("photo_B", std::string{});
        ++mission_id;
        mission_started = chrono::steady_clock::now();
        mission_running = true;

        response->success = true;
        response->message = "Mission started";
        RCLCPP_INFO(node->get_logger(), "Waiting for /start_inspection");

    };
    
    auto start_service = node->create_service<Trigger>("/start_inspection", startInspection);

    RCLCPP_INFO(node->get_logger(), "Waiting for /start_inspection");

    auto getInspectionStatus=[&](Trigger::Request::SharedPtr request,Trigger::Response::SharedPtr response)
    {
        response->success = true;

        if (stop_requested) {
            response->message = "STOPPING";
            return;
        }

        if (mission_running) {
            response->message = "RUNNING";
            if (!battery_received) response->message = "WAITING_FOR_BATTERY";
            return;
        }

        for(auto action : move_actions)
        {
            if(!action->taskFinished())
            {
                response->message = "WAITING_FOR_PREVIOUS_NAVIGATION";
                return;
            }
        }

        response->message = last_result;
    };

    auto status_service = node->create_service<Trigger>("/inspection_status", getInspectionStatus);

    // 六、执行器处理电量消息、定时器、Service 和 Action 回应。
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    while (rclcpp::ok() && !stop_requested) {
        executor.spin_some();
        this_thread::sleep_for(10ms);
    }

    // 七、退出：先请求停止，再保留最多 3 秒接收远端最终结果。
    RCLCPP_INFO(node->get_logger(), "Shutdown: requesting stop");
    timer->cancel();
    tree.haltTree();

    auto allFinished = [&]{
        for (const auto action : move_actions) {
            if (!action->taskFinished()) return false;
        }
        return true;
    };

    const auto stop_deadline = chrono::steady_clock::now() + 3s;
    while (rclcpp::ok() && !allFinished()) {
        if (chrono::steady_clock::now() >= stop_deadline) break;
        executor.spin_some();
        this_thread::sleep_for(10ms);
    }

    const bool confirmed = allFinished();
    if (confirmed) RCLCPP_INFO(node->get_logger(), "Shutdown: no pending navigation task");
    else RCLCPP_ERROR(node->get_logger(), "Shutdown: task end NOT confirmed");

    rclcpp::shutdown();
    return confirmed ? 0 : 2;
}
