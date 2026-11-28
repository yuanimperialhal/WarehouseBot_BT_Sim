#include <chrono>
#include <cmath>
#include <stdexcept>
#include <memory>
#include <string>
#include <vector>
#include <exception>

#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "warehouse_mission_manager/action/transport.hpp"
#include "warehouse_mission_manager/srv/set_transport_paused.hpp"
#include "warehouse_mission_manager/mission_executor.hpp"

using namespace std::chrono_literals;
using Transport = warehouse_mission_manager::action::Transport;
using GoalHandle = rclcpp_action::ServerGoalHandle<Transport>;
using ClientHandle = std::shared_ptr<GoalHandle>;
using SetPaused = warehouse_mission_manager::srv::SetTransportPaused;
using Trigger = std_srvs::srv::Trigger;

static StationCatalog readStations(rclcpp::Node& node)
{
    // Direct ROS runs from the course used A/B coordinate parameters.
    const auto names = node.declare_parameter<std::vector<std::string>>("station_names", {"A", "B"});
    const double ax = node.declare_parameter<double>("station_a_x", 1.5);
    const double ay = node.declare_parameter<double>("station_a_y", -0.55);
    const double bx = node.declare_parameter<double>("station_b_x", -1.0);
    const double by = node.declare_parameter<double>("station_b_y", -0.5);
    const auto xs = node.declare_parameter<std::vector<double>>("station_x", {ax, bx});
    const auto ys = node.declare_parameter<std::vector<double>>("station_y", {ay, by});
    StationCatalog catalog;
    if (names.empty() || names.size() != xs.size() || names.size() != ys.size())
        throw std::invalid_argument("station_names, station_x and station_y must have equal nonzero lengths");
    for (size_t i = 0; i < names.size(); ++i) {
        if (!validStationName(names[i]) || !std::isfinite(xs[i]) || !std::isfinite(ys[i]) ||
            !catalog.stations.emplace(names[i], StationPoint{xs[i], ys[i]}).second)
            throw std::invalid_argument("Invalid or duplicate station: " + names[i]);
    }
    catalog.route = node.declare_parameter<std::vector<std::string>>("inspection_route", {"A", "B"});
    if (catalog.route.empty()) throw std::invalid_argument("Empty inspection route");
    for (const auto& name : catalog.route)
        if (!catalog.stations.count(name)) throw std::invalid_argument("Unknown inspection station: " + name);
    catalog.home = {node.declare_parameter<double>("home_x", -2.0),
                    node.declare_parameter<double>("home_y", -0.5)};
    if (!std::isfinite(catalog.home.x) || !std::isfinite(catalog.home.y))
        throw std::invalid_argument("Invalid HOME coordinates");
    return catalog;
}

class TransportServer : public rclcpp::Node
{
public:
    TransportServer() : Node("transport_server"), catalog_(readStations(*this)),
        manager_(5, declare_parameter<std::string>("history_file", ""), catalog_.names())
    {
        // 创建 manager_ 时，已经把 history_file 参数传给它。
        // manager_ 会读取账本，并标记上次没完成的订单。
        connectAction();
        timer_ = create_wall_timer(500ms, [this]() { onTimer(); });
        RCLCPP_INFO(get_logger(), "Ready: /transport_task, one queue for transport and inspection");
         if (manager_.needsRobotCheck()) 
            RCLCPP_WARN(get_logger(),"RECOVERY_REQUIRED: check old navigation, cargo and charger before /confirm_robot_checked");
    }

    const StationCatalog& stations() const { return catalog_; }

    void attach(MissionExecutor& executor)
    {
        executor_ = &executor;
        // 这个服务在人工核对完成后，解除管理器和执行器里的等待标志。
        recovery_service_ = create_service<Trigger>(
            "/confirm_robot_checked",
            [this](Trigger::Request::SharedPtr,
                   Trigger::Response::SharedPtr response) {
                // 管理器结束中断单，并选择可以执行的下一单。
                const Reply reply = manager_.resolveRecovery();
                response->success = (reply.code == "RECOVERED");

                if (response->success) {
                    // 同时解除执行器里的车辆核对标志。
                    executor_->confirmRobotChecked();
                }

                response->message = reply.code + " " + reply.message;
                RCLCPP_INFO(
                    get_logger(), "%s", response->message.c_str());
            });



        // 这个服务在人工核对完成后，解除管理器和执行器里的等待标志。
        pause_service_ = create_service<SetPaused>(
            "/set_transport_paused",
            [this](SetPaused::Request::SharedPtr request,
                   SetPaused::Response::SharedPtr response) {
                if (request->task_id.empty() ||
                    request->task_id != manager_.activeTask()) {
                    response->success = false;
                    response->message = "NOT_ACTIVE";
                    return;
                }

                const std::string task_state =manager_.state(request->task_id);

                // 等待核对的中断单，继续保留当前状态。
                if (task_state == "CANCELING" || task_state == "RECOVERY_REQUIRED") {
                    response->success = false;
                    response->message = task_state;
                    return;
                }

                prepareActiveOrder(request->task_id);
                const auto [accepted, state] =
                    executor_->setPaused(request->paused);

                response->success = accepted;
                response->message = state;
                RCLCPP_INFO(
                    get_logger(), "[%s] %s -> %s",
                    request->task_id.c_str(),
                    request->paused ? "pause" : "resume",
                    response->message.c_str());
            });
    }

private:
    rclcpp_action::GoalResponse receiveOrder(const Transport::Goal& order)
    {
        TransportTask task;
        task.id = order.task_id;
        task.pickup = order.pickup_station;
        task.dropoff = order.dropoff_station;
        task.type = order.task_type.empty() ? "transport" : order.task_type;

        const Reply reply = manager_.submit(task);
        RCLCPP_INFO(
            get_logger(), "%s %s",
            reply.code.c_str(), reply.message.c_str());

        if (reply.code == "ACCEPTED" || reply.code == "EXISTING") {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }
        return rclcpp_action::GoalResponse::REJECT;
    }

    void onTimer()
    {
        advanceTask();
        replyToClients();
    }

    void prepareActiveOrder(const std::string& id)
    {
        if (id == working_on_) {
            return;
        }

        executor_->start(manager_.activeOrder());
        working_on_ = id;
    }

    rclcpp_action::CancelResponse cancelOrder(const ClientHandle& client)
    {
        const std::string id = client->get_goal()->task_id;
        const std::string before = manager_.state(id);

        if (!manager_.requestCancel(id)) {
            return rclcpp_action::CancelResponse::REJECT;
        }

        if (before == "RUNNING") {
            cancel_started_ = std::chrono::steady_clock::now();
            stop_warning_ = false;

            if (working_on_ == id) {
                executor_->haltForCancel();
            }

            RCLCPP_INFO(get_logger(), "[%s] CANCELING", id.c_str());
        } else if (before == "QUEUED") {
            RCLCPP_INFO(
                get_logger(), "[%s] CANCELED while queued", id.c_str());
        }

        return rclcpp_action::CancelResponse::ACCEPT;
    }

    std::string executionDetail() const
    {
        return executor_->detail();
    }

    void finishCancellation(const std::string& id)
    {
        const bool started = (working_on_ == id);

        if (started && !executor_->navigationSettled()) {
            if (!stop_warning_ &&
                std::chrono::steady_clock::now() - cancel_started_ >= 3s) {
                stop_warning_ = true;
                RCLCPP_WARN(
                    get_logger(), "[%s] CHECK_NAV_STOP", id.c_str());
            }
            return;
        }

        const std::string detail =started ? executionDetail() : "STARTING delivered=false";

        manager_.confirmCanceled(id, detail, executor_->requiresRobotCheck());
        working_on_.clear();
        RCLCPP_INFO(get_logger(), "[%s] CANCELED %s", id.c_str(), detail.c_str());
    }

    void advanceTask()
    {
        const std::string id = manager_.activeTask();
        if (id.empty()) {
            return;
        }

        // 上次退出时没有做完，先等人工核对。
        if (manager_.state(id) == "RECOVERY_REQUIRED") {
            return;
        }

        // 正在撤单，继续等待旧导航收尾。
        if (manager_.state(id) == "CANCELING") {
            finishCancellation(id);
            return;
        }

        prepareActiveOrder(id);
        const auto status = executor_->tick();
        if (status == BT::NodeStatus::RUNNING) {
            return;
        }

        const bool success = (status == BT::NodeStatus::SUCCESS);
        const std::string detail = executionDetail();

        // 将执行结果和车辆待核对状态一起保存。
        const Reply reply = manager_.finish(id, success, detail, executor_->requiresRobotCheck());

        RCLCPP_INFO(get_logger(), "%s %s %s",reply.code.c_str(), reply.message.c_str(), detail.c_str());

        working_on_.clear();
    }

    void replyToClients()
    {
        std::vector<ClientHandle> still_waiting;

        for (const auto& client : clients_) {
            const std::string id = client->get_goal()->task_id;
            const std::string state = manager_.state(id);

            if (state == "QUEUED" ||
                state == "RUNNING" ||
                state == "CANCELING"|| state == "RECOVERY_REQUIRED") {
                if (!client->is_canceling()) {
                    sendProgress(client, id, state);
                }
                still_waiting.push_back(client);
            } else {
                sendResult(client, id, state);
            }
        }

        clients_.swap(still_waiting);
    }

    void sendProgress(
        const ClientHandle& client,
        const std::string& id,
        const std::string& state)
    {
        auto feedback = std::make_shared<Transport::Feedback>();
        feedback->task_id = id;
        feedback->state = state;
        feedback->step = "WAITING";

        if (state == "RUNNING") {
            if (id == working_on_) {
                feedback->state = executor_->controlState();
                feedback->step = executor_->step();
            } else {
                feedback->step = "STARTING";
            }
        } else if (state == "CANCELING") {
            feedback->step =
                stop_warning_ ? "CHECK_NAV_STOP" : "WAIT_NAV_STOP";
        }

        
        
        // 告诉请求者，这张中断单正在等待核对。
        if (state == "RECOVERY_REQUIRED") {
            feedback->step = "CHECK_ROBOT";
        }

        // 车辆待核对时，排队单也说明等待原因。
        if (state == "QUEUED" && manager_.needsRobotCheck()) {
            feedback->step = "CHECK_ROBOT";
        }
        
        // 全部填写完，再发送给客户端。
        client->publish_feedback(feedback);
    }

    void sendResult(
        const ClientHandle& client,
        const std::string& id,
        const std::string& state)
    {
        auto result = std::make_shared<Transport::Result>();
        result->task_id = id;
        result->state = state;
        result->message = manager_.resultMessage(id);

        if (state == "SUCCEEDED") {
            client->succeed(result);
        } else if (state == "CANCELED" && client->is_canceling()) {
            client->canceled(result);
        } else {
            // 同号的其他请求也会收到业务结果 CANCELED。
            client->abort(result);
        }
    }

    void connectAction()
    {
        using Goal = std::shared_ptr<const Transport::Goal>;

        auto request =
            [this](const rclcpp_action::GoalUUID&, Goal goal) {
                return receiveOrder(*goal);
            };

        auto cancel = [this](ClientHandle client) {
            return cancelOrder(client);
        };

        auto accepted = [this](ClientHandle client) {
            clients_.push_back(client);
        };

        server_ = rclcpp_action::create_server<Transport>(
            this, "/transport_task", request, cancel, accepted);
    }

    const StationCatalog catalog_;
    TaskManager manager_;
    std::vector<ClientHandle> clients_;
    std::string working_on_;

    std::chrono::steady_clock::time_point cancel_started_;
    bool stop_warning_ = false;

    MissionExecutor* executor_ = nullptr;
    rclcpp_action::Server<Transport>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<SetPaused>::SharedPtr pause_service_;
    rclcpp::Service<Trigger>::SharedPtr recovery_service_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int exit_code = 0;

    try {
        auto node = std::make_shared<TransportServer>();
        MissionExecutor executor(node, node->stations());
        node->attach(executor);

        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("transport_server"),"Stopped: %s", error.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}