#include "trace_task.hpp"

#include <rcutils/logging.h>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// No rclcpp::init(), ROS nodes, services, or application processes are created.
// Only the real TraceTask and controlled BT children are instantiated.
namespace {
using Status = BT::NodeStatus;
std::vector<std::string> messages;

void require(bool condition, const std::string& description)
{
    if (!condition) throw std::runtime_error(description);
}

void capture(const rcutils_log_location_t*, int, const char*,
             rcutils_time_point_value_t, const char* format, va_list* args)
{
    char buffer[4096];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    messages.emplace_back(buffer);
}

class LogCapture {
public:
    LogCapture()
    {
        require(rcutils_logging_initialize() == RCUTILS_RET_OK,
                "logging initialization failed");
        previous_ = rcutils_logging_get_output_handler();
        rcutils_logging_set_output_handler(capture);
        require(rcutils_logging_set_logger_level("trace_task_tests", RCUTILS_LOG_SEVERITY_INFO)
                    == RCUTILS_RET_OK, "cannot enable INFO logs");
    }

    ~LogCapture()
    {
        rcutils_logging_set_output_handler(previous_);
        const auto result = rcutils_logging_shutdown();
        if (result != RCUTILS_RET_OK) {
            std::fputs("Test cleanup warning: rcutils_logging_shutdown failed\n", stderr);
        }
    }

private:
    rcutils_logging_output_handler_t previous_{};
};

class ScriptedChild : public BT::TreeNode {
public:
    explicit ScriptedChild(std::vector<Status> script)
        : BT::TreeNode("child", {}), script_(std::move(script)) {}

    BT::NodeType type() const override { return BT::NodeType::ACTION; }
    void halt() override { ++halt_count; resetStatus(); }

    int tick_count = 0;
    int halt_count = 0;

private:
    Status tick() override
    {
        ++tick_count;
        const auto index = static_cast<std::size_t>(tick_count - 1);
        return script_.at(index < script_.size() ? index : script_.size() - 1);
    }

    std::vector<Status> script_;
};

std::size_t count(const std::string& text)
{
    std::size_t found = 0;
    for (const auto& message : messages) {
        if (message.find(text) != std::string::npos) ++found;
    }
    return found;
}

double elapsedFor(const std::string& result)
{
    const auto prefix = "Trace[A]: " + result + ", elapsed=";
    for (auto it = messages.rbegin(); it != messages.rend(); ++it) {
        if (it->find(prefix) == 0) {
            const auto elapsed = std::stod(it->substr(prefix.size()));
            require(std::isfinite(elapsed) && elapsed >= 0.0, "invalid logged duration");
            return elapsed;
        }
    }
    throw std::runtime_error("missing duration for " + result);
}

void test(const std::string& scenario)
{
    auto logger = rclcpp::get_logger("trace_task_tests");
    if (scenario == "success_passthrough" || scenario == "failure_passthrough") {
        const auto expected = scenario == "success_passthrough" ? Status::SUCCESS : Status::FAILURE;
        const std::string text = expected == Status::SUCCESS ? "SUCCESS" : "FAILURE";
        ScriptedChild child({expected});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        require(trace.executeTick() == expected, "terminal result was changed");
        require(trace.status() == expected, "decorator terminal status mismatch");
        require(child.status() == Status::IDLE, "terminal child was not reset");
        require(child.tick_count == 1 && child.halt_count == 0, "child tick/halt count mismatch");
        require(count("Trace[A]: START") == 1 && count("Trace[A]: " + text + ",") == 1,
                "incorrect start/terminal log count");
        require(count("HALTED") == 0, "normal terminal result emitted HALTED");
        (void)elapsedFor(text);
    } else if (scenario == "running_single_start") {
        ScriptedChild child({Status::RUNNING, Status::RUNNING, Status::SUCCESS});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        require(trace.executeTick() == Status::RUNNING, "first RUNNING was changed");
        require(trace.status() == Status::RUNNING && child.status() == Status::RUNNING,
                "RUNNING status was not retained");
        require(trace.executeTick() == Status::RUNNING, "second RUNNING was changed");
        require(count("Trace[A]: START") == 1 && count("SUCCESS,") == 0,
                "START repeated or terminal was logged too early");
        require(trace.executeTick() == Status::SUCCESS, "completion was not forwarded");
        require(child.tick_count == 3 && count("Trace[A]: START") == 1 && count("SUCCESS,") == 1,
                "incorrect multi-tick behavior");
    } else if (scenario == "halt_propagation_reset") {
        ScriptedChild child({Status::RUNNING});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        require(trace.executeTick() == Status::RUNNING, "child did not run");
        require(trace.executeTick() == Status::RUNNING, "child did not stay running");
        trace.halt();
        trace.halt();
        require(child.halt_count == 1, "halt was not passed exactly once to the running child");
        require(trace.status() == Status::IDLE && child.status() == Status::IDLE,
                "direct halt did not reset both statuses");
        require(count("Trace[A]: START") == 1 && count("Trace[A]: HALTED,") == 1,
                "halt logs duplicated or missing");
        require(count("SUCCESS,") == 0 && count("FAILURE,") == 0,
                "halt was confused with a terminal tree result");
        (void)elapsedFor("HALTED");
    } else if (scenario == "restart_after_terminal") {
        ScriptedChild child({Status::SUCCESS, Status::SUCCESS});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        require(trace.executeTick() == Status::SUCCESS, "first completion failed");
        trace.halt();
        require(trace.status() == Status::IDLE, "completed decorator did not reset");
        require(trace.executeTick() == Status::SUCCESS, "second completion failed");
        require(child.tick_count == 2 && child.halt_count == 0, "restart child counts mismatch");
        require(count("Trace[A]: START") == 2 && count("Trace[A]: SUCCESS,") == 2,
                "new execution did not get its own start and result");
        require(count("HALTED") == 0, "cleanup of a completed execution emitted HALTED");
    } else if (scenario == "restart_after_halt") {
        ScriptedChild child({Status::RUNNING, Status::SUCCESS});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        require(trace.executeTick() == Status::RUNNING, "first execution did not run");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        trace.halt();
        require(elapsedFor("HALTED") >= 0.08, "first execution duration was not recorded");
        const auto before = std::chrono::steady_clock::now();
        require(trace.executeTick() == Status::SUCCESS, "restart failed");
        const double second_call_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - before).count();
        require(elapsedFor("SUCCESS") <= second_call_seconds + 0.02,
                "restart duration includes time from the halted execution");
        require(child.tick_count == 2 && child.halt_count == 1, "restart child counts mismatch");
        require(count("Trace[A]: START") == 2 && count("Trace[A]: HALTED,") == 1
                    && count("Trace[A]: SUCCESS,") == 1,
                "restart logs missing or duplicated");
    } else if (scenario == "rejects_idle") {
        ScriptedChild child({Status::IDLE});
        TraceTask trace("A", {}, logger);
        trace.setChild(&child);

        bool rejected = false;
        try { (void)trace.executeTick(); }
        catch (const BT::LogicError&) { rejected = true; }
        require(rejected, "illegal IDLE child result was accepted");
        require(count("SUCCESS,") == 0 && count("FAILURE,") == 0,
                "illegal IDLE was reported as a business result");
        trace.halt();
        require(trace.status() == Status::IDLE && child.status() == Status::IDLE,
                "cleanup after illegal child result failed");
    } else {
        throw std::runtime_error("unknown scenario: " + scenario);
    }
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        require(argc == 2, "expected one scenario argument");
        LogCapture logs;
        test(argv[1]);
        std::cout << "PASS " << argv[1] << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        for (const auto& message : messages) std::cerr << "  " << message << '\n';
        return 1;
    }
}
