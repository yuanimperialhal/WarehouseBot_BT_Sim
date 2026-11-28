#include "move_robot.hpp"
#include <cmath>

using namespace std;

// 创建导航客户端，服务器名字由 ROS 参数指定。
MoveRobot::MoveRobot(const string& name, const BT::NodeConfiguration& config,
                     rclcpp::Node::SharedPtr node)
    : BT::StatefulActionNode(name, config), node_(node)
{
    const auto action_name = node_->get_parameter("navigation_action").as_string();
    client_ = rclcpp_action::create_client<Navigate>(node_, action_name);
}

// 声明从 XML 接收的目标坐标。
BT::PortsList MoveRobot::providedPorts() 
{
    return { BT::InputPort<double>("x"), BT::InputPort<double>("y"),BT::OutputPort<bool>("aborted") };
}

// 退出程序时，用来判断远端导航任务是否已经结束。
bool MoveRobot::taskFinished() const { return !state_ || state_->finished; }

// 第一次执行：准备任务记录，设置回调，发送导航目标。
BT::NodeStatus MoveRobot::onStart() 
{
    state_ = make_shared<State>();
    if (config().output_ports.count("aborted")) {setOutput("aborted", false);}
    const auto timeout = node_->get_parameter("navigation_timeout").as_int();
    deadline_ = Clock::now() + chrono::seconds(timeout);

    if (!client_->action_server_is_ready()) {
        state_->finished = true;
        RCLCPP_WARN(node_->get_logger(), "Move: navigation server unavailable");
        return BT::NodeStatus::FAILURE;
    }

    // 回调拿到本次任务的记录，后续消息都写入这份记录。
    auto state = state_;
    auto logger = node_->get_logger();
    weak_ptr<Client> weak_client = client_;
    Client::SendGoalOptions options;

    // ① 接单回复：接受目标后，仍然是 RUNNING。
    options.goal_response_callback = [state, logger, weak_client](GoalHandle::SharedPtr handle) {
        state->handle = handle;
        if (!handle) {
            state->finished = true;
            state->status = BT::NodeStatus::FAILURE;
            RCLCPP_WARN(logger, "Move: goal rejected");
            return;
        }
        RCLCPP_INFO(logger, "Move: goal accepted");

        // 发出目标后立刻按 Ctrl+C，接单回复可能此时才到。
        if (state->stopped) {
            if (auto client = weak_client.lock()) requestCancel(state, client, logger);
        }
    };

    // ② 进度反馈：打印剩余距离。
    options.feedback_callback = [state, logger](GoalHandle::SharedPtr, const shared_ptr<const Navigate::Feedback> feedback) {
        if (!state->stopped) RCLCPP_INFO(logger, "Move: distance remaining = %.1f m", feedback->distance_remaining);
    };

    // ③ 最终结果：写入记录，下一次 tick 再交给行为树。
    options.result_callback = [state, logger](const GoalHandle::WrappedResult& result) {
        const auto code = result.code;
        state->finished = code == rclcpp_action::ResultCode::SUCCEEDED
                        || code == rclcpp_action::ResultCode::ABORTED
                        || code == rclcpp_action::ResultCode::CANCELED;

        if (state->stopped) {
            const char* outcome = "UNKNOWN";
            if (code == rclcpp_action::ResultCode::SUCCEEDED) outcome = "SUCCEEDED";
            else if (code == rclcpp_action::ResultCode::ABORTED) outcome = "ABORTED";
            else if (code == rclcpp_action::ResultCode::CANCELED) outcome = "CANCELED";
            RCLCPP_INFO(logger, "Move: final result after halt = %s", outcome);
            return;
        }

        state->aborted = (code == rclcpp_action::ResultCode::ABORTED);
        const bool success = code == rclcpp_action::ResultCode::SUCCEEDED;
        state->status = success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        RCLCPP_INFO(logger, "Move: result -> %s", success ? "SUCCESS" : "FAILURE");
    };

    // 从 XML 输入端口读取目标坐标。
    double x = 0.0, y = 0.0;
    if (!getInput("x", x) || !getInput("y", y) ||
        !std::isfinite(x) || !std::isfinite(y)) {
        state_->finished = true;
        RCLCPP_ERROR(logger, "Move: invalid x/y -> FAILURE");
        return BT::NodeStatus::FAILURE;
    }
    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;

    client_->async_send_goal(goal, options);
    RCLCPP_INFO(logger, "Move: goal sent (%g, %g) -> RUNNING", goal.pose.pose.position.x, goal.pose.pose.position.y);
    return BT::NodeStatus::RUNNING;
}

// 后续 tick：读取导航结果，并检查是否超时。
BT::NodeStatus MoveRobot::onRunning()
{
    if (state_->status != BT::NodeStatus::RUNNING)
    { 
        if (config().output_ports.count("aborted")) 
            setOutput("aborted", state_->aborted);
            return state_->status;
    }

    if (Clock::now() >= deadline_) {
        RCLCPP_WARN(node_->get_logger(), "Move: timeout -> FAILURE");
        onHalted();
        return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
}

void MoveRobot::onHalted()
{
    if (!state_ || state_->stopped) return;
    state_->stopped = true;
    RCLCPP_INFO(node_->get_logger(), "Move: halted");
    requestCancel(state_, client_, node_->get_logger());
}

// 发送一次取消请求；取消被接受后，仍需等待最终结果。
void MoveRobot::requestCancel(shared_ptr<State> state, Client::SharedPtr client,
                              rclcpp::Logger logger)
{
    if (state->cancel_sent || state->finished || !rclcpp::ok()) return;

    auto handle = state->handle.lock();
    if (!handle) return;

    state->cancel_sent = true;
    RCLCPP_INFO(logger, "Move: cancel requested");

    client->async_cancel_goal(handle, [state, logger](Client::CancelResponse::SharedPtr response) {
        if (state->finished) return;

        const bool accepted = response->return_code == Client::CancelResponse::ERROR_NONE
                           && !response->goals_canceling.empty();

        if (accepted) {
            RCLCPP_INFO(logger, "Move: cancel accepted; waiting for final result");
        } else {
            RCLCPP_WARN(logger, "Move: cancel rejected; task end not confirmed");
        }
    });
}