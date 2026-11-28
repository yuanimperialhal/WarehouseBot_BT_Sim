#pragma once

#include <iomanip>
#include <sstream>
#include "warehouse_mission_manager/station_catalog.hpp"
#include "warehouse_mission_manager/transport_executor.hpp"
#include "warehouse_mission_manager/inspection_executor.hpp"

// 只负责选用原业务执行器；排队、去重和任务状态仍由原 TaskManager 管理。
class MissionExecutor
{
public:
    MissionExecutor(rclcpp::Node::SharedPtr node, const StationCatalog& catalog)
        : transport_(node, catalog), inspection_(node, catalog) {}

    void start(const TransportTask& task)
    {
        if (!navigationSettled()) throw std::logic_error("Previous navigation is still active");
        inspecting_ = task.type == "inspection";
        if (inspecting_) inspection_.start(task);
        else transport_.start(task);
    }

    BT::NodeStatus tick() { return inspecting_ ? inspection_.tick() : transport_.tick(); }
    void haltForCancel()
    {
        if (inspecting_) inspection_.haltForCancel();
        else transport_.haltForCancel();
    }
    bool navigationSettled() const
    {
        return transport_.navigationSettled() && inspection_.navigationSettled();
    }
    std::pair<bool, const char*> setPaused(bool paused)
    {
        // 原巡检没有暂停语义；不能停 tick 后让导航继续运行或超时。
        if (inspecting_) return {false, "UNSUPPORTED_TASK_TYPE"};
        return transport_.setPaused(paused);
    }
    const char* controlState() const { return inspecting_ ? "RUNNING" : transport_.controlState(); }
    std::string step() const { return inspecting_ ? inspection_.step() : transport_.step(); }
    bool requiresRobotCheck() const { return transport_.requiresRobotCheck(); }
    void confirmRobotChecked() { transport_.confirmRobotChecked(); }
    std::string detail() const
    {
        if (!inspecting_) return transport_.step() +
            (transport_.delivered() ? " delivered=true" : " delivered=false");
        const auto legacy = inspection_.legacyPhotoPaths();
        const auto photos = inspection_.photoPaths();
        const auto& stations = inspection_.routeStations();
        std::ostringstream route;
        for (std::size_t index = 0; index < stations.size(); ++index) {
            if (index) route << ',';
            route << stations[index];
        }
        std::ostringstream output;
        output << inspection_.step() << " report=" << std::quoted(inspection_.reportPath())
               << " photo_A=" << std::quoted(legacy.at(0))
               << " photo_B=" << std::quoted(legacy.at(1))
               << " error=" << std::quoted(inspection_.reportError())
               << " route=" << std::quoted(route.str()) << " photo_count=" << photos.size();
        for (std::size_t index = 0; index < photos.size(); ++index)
            output << " photo_" << index << '=' << std::quoted(photos[index]);
        return output.str();
    }

private:
    TransportExecutor transport_;
    InspectionExecutor inspection_;
    bool inspecting_ = false;
};
