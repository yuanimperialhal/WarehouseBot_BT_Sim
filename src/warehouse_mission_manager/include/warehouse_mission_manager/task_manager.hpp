#pragma once

#include <algorithm>
#include <cstddef>
#include <deque>
#include <utility>
#include "warehouse_mission_manager/station_catalog.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

using namespace std;

// 调用者交给管理器的搬运单。
struct TransportTask
{
    string id;       // 任务号，例如 T001。
    string pickup;   // 取货站，例如 A。
    string dropoff;  // 交货站，例如 B。
    string type = "transport";  // transport / inspection；巡检使用项目配置的路线。
};

// 整张订单的状态。行为树内部还会有自己的节点状态。
enum class TaskState {
    QUEUED,             // 排队中。
    RUNNING,            // 执行中。
    SUCCEEDED,          // 已成功。
    CANCELING,          // 正在撤单，等旧导航结束。
    CANCELED,           // 已撤销。
    FAILED,             // 已失败。
    RECOVERY_REQUIRED   // 重启前没做完，等人工核对。
};

// 日志和账本保存状态名称，便于直接阅读。
inline string stateName(TaskState state)
{
    switch (state) {
        case TaskState::QUEUED: return "QUEUED";
        case TaskState::RUNNING: return "RUNNING";
        case TaskState::SUCCEEDED: return "SUCCEEDED";
        case TaskState::CANCELING: return "CANCELING";
        case TaskState::CANCELED: return "CANCELED";
        case TaskState::FAILED: return "FAILED";
        case TaskState::RECOVERY_REQUIRED: return "RECOVERY_REQUIRED";
    }
    return "UNKNOWN";
}

// 管理器给调用者的答复。
struct Reply
{
    string code;     // 处理结果，例如 ACCEPTED、QUEUE_FULL。
    string message;  // 这次处理的具体说明。
};

class TaskManager
{
public:
    // 程序启动时创建管理器。
    // 给出账本路径，就先读旧记录；路径留空，就只在内存里管理订单。
    explicit TaskManager(
        size_t max_waiting = 5,
        const string& history_file = "",
        std::set<string> station_names = {"A", "B"})
        : station_names_(std::move(station_names)), max_waiting_tasks_(max_waiting)
    {
        if (history_file.empty()) {
            return;
        }

        // 将相对路径、符号链接等整理成同一个实际路径。
        // 这样用不同写法指向同一本账时，仍会使用同一把文件锁。
        std::filesystem::path absolute_path = std::filesystem::absolute(history_file);
        std::filesystem::path actual_path = std::filesystem::weakly_canonical(absolute_path);
        history_file_ = actual_path.string();
        std::filesystem::create_directories(actual_path.parent_path());

        // lock_fd_ 是系统返回的文件编号，负数表示打开失败。
        const string lock_file = history_file_ + ".lock";
        lock_fd_ = open(lock_file.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
        if (lock_fd_ < 0) {
            throw std::runtime_error("Cannot open history lock: " + history_file_);
        }

        try {
            // 同一时刻只允许一个进程修改这本账。
            if (flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
                throw std::runtime_error("History is already in use: " + history_file_);
            }

            load();  // 读旧账，并标记需要核对的中断单。
            save();  // 将恢复后的状态写回账本。
        } catch (...) {
            // 启动失败时也要释放文件，随后把错误交给调用者。
            close(lock_fd_);
            throw;
        }
    }

    // 管理器销毁时关闭锁文件，其他进程才能接手这本账。
    ~TaskManager()
    {
        if (lock_fd_ >= 0) {
            close(lock_fd_);
        }
    }

    // 每个管理器独占自己的账本和文件锁，因此禁止复制整个对象。
    TaskManager(const TaskManager&) = delete;
    TaskManager& operator=(const TaskManager&) = delete;

    // 接单的顺序是校验、查重、排队、保存，最后给调用者答复。
    Reply submit(const TransportTask& task)
    {
        ensureStorage();

        if (task.id.find_first_not_of(" \t\r\n") == string::npos) {
            return {"INVALID_TASK", "empty task id"};
        }

        // 总表里已有这个任务号，就核对原单。
        // old->second 表示在总表中查到的那一份订单记录。
        auto old = records_.find(task.id);
        if (old != records_.end()) {
            const TransportTask& original = old->second.task;
            if (original.pickup != task.pickup || original.dropoff != task.dropoff || original.type != task.type) {
                return {"ID_CONFLICT", task.id};
            }
            return {"EXISTING", task.id + " " + stateName(old->second.state)};
        }

        // 搬运校验取送站；巡检使用配置路线，订单不填取送站。
        if (!validTask(task) || !stationsAvailable(task)) {
            return {"INVALID_TASK", "transport needs two distinct configured stations; inspection needs empty stations"};
        }

        // 车辆忙或待核对时，新订单只能占用等待队列的位置。
        const bool robot_is_unavailable = !active_task_id_.empty() || robot_needs_check_;
        const bool queue_is_full = waiting_task_ids_.size() >= max_waiting_tasks_;
        if (robot_is_unavailable && queue_is_full) {
            return {"QUEUE_FULL", task.id};
        }

        // 先将订单记入总表，再把单号放到队尾。
        Record record;
        record.task = task;
        record.state = TaskState::QUEUED;
        records_.emplace(task.id, record);
        waiting_task_ids_.push_back(task.id);

        startNext();  // 车辆有空时，取队首作为活动单。
        save();       // 保存成功后，才能回 ACCEPTED。
        return {"ACCEPTED", task.id + " " + stateName(records_.at(task.id).state)};
    }

    // 收到撤单请求。返回 true 表示受理了这次请求。
    bool requestCancel(const string& id)
    {
        ensureStorage();

        auto found = records_.find(id);
        if (found == records_.end()) {
            return false;
        }
        Record& order = found->second;

        if (order.state == TaskState::QUEUED) {
            // 排队单尚未开始执行，找到它在队列中的位置，再删除。
            auto position = std::find(waiting_task_ids_.begin(), waiting_task_ids_.end(), id);
            if (position != waiting_task_ids_.end()) {
                waiting_task_ids_.erase(position);
            }
            order.state = TaskState::CANCELED;
            order.message = "WAITING delivered=false";
            save();
            return true;
        }

        if (order.state == TaskState::RUNNING) {
            // 活动单先保留执行位置，等外面的导航收尾。
            order.state = TaskState::CANCELING;
            save();
        }

        // 同一张单重复请求撤销时，仍然返回已受理。
        return order.state == TaskState::CANCELING;
    }

    // 服务端确认旧导航已结束以后，才调用这个函数完成撤单。
    void confirmCanceled(
        const string& id,
        const string& detail,
        bool robot_check = false)
    {
        ensureStorage();
        if (id != active_task_id_ || state(id) != "CANCELING") {
            return;
        }

        Record& order = records_.at(id);
        order.state = TaskState::CANCELED;
        order.message = detail;

        // 车上有货或设备状态待核对时，保留车辆占用标志。
        if (robot_check) {
            robot_needs_check_ = true;
        }

        active_task_id_.clear();
        startNext();
        save();
    }

    // 收到一张订单的执行结果。旧单的迟到结果不能改变新单。
    Reply finish(
        const string& id,
        bool success,
        const string& message = "",
        bool robot_check = false)
    {
        ensureStorage();
        if (active_task_id_.empty() || active_task_id_ != id) {
            return {"NOT_ACTIVE", id};
        }

        Record& order = records_.at(id);
        if (order.state != TaskState::RUNNING) {
            return {stateName(order.state), id};
        }

        if (success) {
            order.state = TaskState::SUCCEEDED;
        } else {
            order.state = TaskState::FAILED;
        }
        order.message = message;

        if (robot_check) {
            robot_needs_check_ = true;
        }

        const string finished_state = stateName(order.state);
        active_task_id_.clear();
        startNext();
        save();
        return {"FINISHED", id + " " + finished_state};
    }

    // 有车辆核对标志，或活动单属于重启后的中断单，都要等待核对。
    bool needsRobotCheck() const
    {
        ensureStorage();
        if (robot_needs_check_) {
            return true;
        }
        if (active_task_id_.empty()) {
            return false;
        }
        return records_.at(active_task_id_).state == TaskState::RECOVERY_REQUIRED;
    }

    // 操作人员确认车辆和货物状态以后，调用这个函数。
    // 本课程选择结束中断单，再放行等待队列中的下一单。
    Reply resolveRecovery()
    {
        if (!needsRobotCheck()) {
            return {"NO_RECOVERY", "No robot check pending"};
        }

        const string interrupted_id = active_task_id_;
        if (!interrupted_id.empty()) {
            Record& order = records_.at(interrupted_id);
            order.state = TaskState::FAILED;
            order.message = "RECOVERY_REQUIRED interrupted order terminated after robot check";
            active_task_id_.clear();
        }

        robot_needs_check_ = false;
        startNext();
        save();
        return {"RECOVERED", "Robot checked; interrupted order " + interrupted_id + " ended"};
    }

    // 以下函数供命令行、ROS 服务端查询订单信息。
    string state(const string& id) const
    {
        ensureStorage();
        auto found = records_.find(id);
        if (found == records_.end()) {
            return "NOT_FOUND";
        }
        return stateName(found->second.state);
    }

    const TransportTask& activeOrder() const
    {
        ensureStorage();
        return records_.at(active_task_id_).task;
    }

    const string& resultMessage(const string& id) const
    {
        ensureStorage();
        return records_.at(id).message;
    }

    const string& activeTask() const
    {
        ensureStorage();
        return active_task_id_;
    }

    size_t waitingCount() const
    {
        ensureStorage();
        return waiting_task_ids_.size();
    }

private:
    // 总表中的一条记录包含原订单、当前状态和结果说明。
    struct Record
    {
        TransportTask task;
        TaskState state = TaskState::QUEUED;
        string message;
    };

    bool stationsAvailable(const TransportTask& task) const
    {
        return task.type == "inspection" ||
               (station_names_.count(task.pickup) && station_names_.count(task.dropoff));
    }

    // 只有车辆可用且队列有人等待时，才取出下一单。
    void startNext()
    {
        // 车辆和货物还在等核对，先保留等待队列。
        if (robot_needs_check_) {
            return;
        }
        // 已经有一张活动单，继续等它结束。
        if (!active_task_id_.empty()) {
            return;
        }
        // 队列为空，当前没有订单可选。
        if (waiting_task_ids_.empty()) {
            return;
        }

        // 取出队首单号，将它登记为当前执行单。
        active_task_id_ = waiting_task_ids_.front();
        waiting_task_ids_.pop_front();
        records_.at(active_task_id_).state = TaskState::RUNNING;
    }

    // 写账失败后，内存中的新状态可能没有进入文件。
    // 此时将错误交给调用者，避免继续接单或报告未保存的结果。
    void ensureStorage() const
    {
        if (history_write_failed_) {
            throw std::runtime_error("History write failed; restart after checking storage");
        }
    }

    // 每次写入一张完整订单。
    // quoted 会处理字符串里的空格、引号和反斜杠，供 load 正确读取。
    static bool validTask(const TransportTask& task)
    {
        if (task.type == "inspection") return task.pickup.empty() && task.dropoff.empty();
        return task.type == "transport" && validStationName(task.pickup) &&
               validStationName(task.dropoff) && task.pickup != task.dropoff;
    }

    void writeRecord(std::ofstream& output, const string& id) const
    {
        const Record& order = records_.at(id);
        output << std::quoted(id) << ' '
               << std::quoted(order.task.pickup) << ' '
               << std::quoted(order.task.dropoff) << ' '
               << std::quoted(order.task.type) << ' '
               << std::quoted(stateName(order.state)) << ' '
               << std::quoted(order.message) << '\n';
    }

    // 保存顺序是活动单、排队单、已结束的订单。
    // 排队单按队列顺序写入，因此重启后仍保持先来先执行。
    void save()
    {
        ensureStorage();
        if (history_file_.empty()) {
            return;
        }

        const string temporary_file = history_file_ + ".tmp";
        try {
            std::ofstream output(temporary_file);
            output.exceptions(std::ios::failbit | std::ios::badbit);

            // 文件头依次保存格式标记、版本、订单数、车辆核对标志。
            output << "BT_TASKS 2 " << records_.size() << ' '
                   << robot_needs_check_ << '\n';

            if (!active_task_id_.empty()) {
                writeRecord(output, active_task_id_);
            }
            for (const string& id : waiting_task_ids_) {
                writeRecord(output, id);
            }
            for (const auto& entry : records_) {
                const string& id = entry.first;
                const Record& order = entry.second;
                const bool already_written =
                    id == active_task_id_ || order.state == TaskState::QUEUED;
                if (!already_written) {
                    writeRecord(output, id);
                }
            }

            // 临时文件完整写入并关闭后，再替换正式账本。
            output.close();
            std::filesystem::rename(temporary_file, history_file_);
        } catch (...) {
            history_write_failed_ = true;
            throw;
        }
    }

    // 把账本里的文字转成程序使用的状态。
    // 这里展开写，便于逐个对应 enum 中的状态。
    static TaskState parseState(const string& name, const string& error)
    {
        if (name == "QUEUED") return TaskState::QUEUED;
        if (name == "RUNNING") return TaskState::RUNNING;
        if (name == "SUCCEEDED") return TaskState::SUCCEEDED;
        if (name == "CANCELING") return TaskState::CANCELING;
        if (name == "CANCELED") return TaskState::CANCELED;
        if (name == "FAILED") return TaskState::FAILED;
        if (name == "RECOVERY_REQUIRED") return TaskState::RECOVERY_REQUIRED;
        throw std::runtime_error(error);
    }

    // 启动时读旧账，恢复总表、等待队列以及待核对的活动单。
    void load()
    {
        if (!std::filesystem::exists(history_file_)) {
            return;  // 第一次运行，账本会由 save 创建。
        }

        std::ifstream input(history_file_);
        const string error = "Invalid or unreadable history: " + history_file_;
        string format_name;
        int version = 0;
        size_t order_count = 0;
        int saved_robot_check = 0;

        // 先检查文件头，确认读到的是本程序支持的账本。
        if (!(input >> format_name >> version >> order_count >> saved_robot_check)) {
            throw std::runtime_error(error);
        }
        if (format_name != "BT_TASKS" || (version != 1 && version != 2)) {
            throw std::runtime_error(error);
        }
        if (saved_robot_check != 0 && saved_robot_check != 1) {
            throw std::runtime_error(error);
        }
        robot_needs_check_ = (saved_robot_check == 1);

        for (size_t i = 0; i < order_count; ++i) {
            Record order;
            string saved_state;

            // 每张单依次读取任务号、取货站、交货站、状态、结果说明。
            if (!(input >> std::quoted(order.task.id)
                        >> std::quoted(order.task.pickup)
                        >> std::quoted(order.task.dropoff))) {
                throw std::runtime_error(error);
            }
            // 旧版账本没有任务类型，按原搬运任务读取。
            if (version == 2 && !(input >> std::quoted(order.task.type))) {
                throw std::runtime_error(error);
            }
            if (!(input >> std::quoted(saved_state) >> std::quoted(order.message))) {
                throw std::runtime_error(error);
            }

            // 文件损坏时报告错误，避免用不完整的记录启动任务。
            if (order.task.id.find_first_not_of(" \t\r\n") == string::npos ||
                !validTask(order.task)) {
                throw std::runtime_error(error);
            }
            order.state = parseState(saved_state, error);

            // Retain historic results across station edits. A queued delivery
            // that lost a station cannot be dispatched after recovery.
            if (order.state == TaskState::QUEUED && !stationsAvailable(order.task)) {
                order.state = TaskState::FAILED;
                order.message = "STATION_REMOVED: " + order.task.pickup + " -> " + order.task.dropoff;
            }

            // 退出前还没完成的动作，需要人工核对车辆和货物。
            if (order.state == TaskState::RUNNING || order.state == TaskState::CANCELING) {
                order.state = TaskState::RECOVERY_REQUIRED;
            }

            // 保存到总表。账本里同一个任务号出现两次也属于错误。
            auto inserted = records_.emplace(order.task.id, order);
            if (!inserted.second) {
                throw std::runtime_error(error);
            }

            if (order.state == TaskState::QUEUED) {
                waiting_task_ids_.push_back(order.task.id);
            }
            if (order.state == TaskState::RECOVERY_REQUIRED) {
                if (!active_task_id_.empty()) {
                    throw std::runtime_error(error);
                }
                active_task_id_ = order.task.id;
            }
        }

        // 订单读完后只允许剩下空白字符。
        input >> std::ws;
        if (!input.eof() || input.bad()) {
            throw std::runtime_error(error);
        }

        // 有等待队列时，应当有活动单或车辆待核对的原因。
        const bool queue_has_orders = !waiting_task_ids_.empty();
        const bool active_slot_is_empty = active_task_id_.empty();
        if (queue_has_orders && active_slot_is_empty && !robot_needs_check_) {
            throw std::runtime_error(error);
        }
    }

    // 总表保留所有接过的订单，包括已结束的订单，用来识别重复提交。
    std::set<string> station_names_;
    unordered_map<string, Record> records_;

    // 等待队列只保存任务号，队首先执行。
    deque<string> waiting_task_ids_;

    // 当前占着执行位置的任务号。等待重启核对时也占着这个位置。
    string active_task_id_;
    size_t max_waiting_tasks_;

    string history_file_;                 // 正式账本的路径。
    int lock_fd_ = -1;                     // 系统返回的锁文件编号。
    bool history_write_failed_ = false;    // 上一次写账是否失败。
    bool robot_needs_check_ = false;       // 车辆或货物是否需要人工核对。
};
