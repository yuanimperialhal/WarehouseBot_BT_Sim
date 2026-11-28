# 项目架构

一个任务中心统一管理搬运与巡检。任务类型在提交订单时选择，作业站点与巡检路线在 YAML 中维护。

![统一任务中心架构](architecture.png)

[查看 SVG](architecture.svg) · [项目入口](../README.md) · [迁移对照](MIGRATION.md) · [验证记录](VALIDATION.md)

## 一个中心，两类任务

`/transport_task` Action 接收 `transport` 与 `inspection`。两类任务共用 Stage 5 的 `TaskManager`：输入校验、任务号去重、FIFO 排队、一个活动任务位置、最多五个等待任务以及持久化账本。任务号在两类任务之间唯一。

`MissionExecutor` 根据活动任务的类型选择执行器：

| 执行器 | 来源与职责 |
| --- | --- |
| `TransportExecutor` | 复用 Stage 5 的搬运树、有限导航重试、`BatteryLeg`、模拟装卸与充电、暂停和继续处理。取送位置来自统一站点表。 |
| `InspectionExecutor` | 复用 Stage 3 的导航、检查、拍照与报告节点，按配置路线逐站执行，结束后返航并保存报告。 |

两个执行器由同一个中心按队列顺序驱动。巡检也通过原 Action 的任务反馈与结果返回状态；照片和报告路径随巡检结果保存在任务账本中。

## 一份项目配置

入口为 [`project.yaml`](../src/warehouse_mission_manager/config/project.yaml)，由 [`start.sh`](../start.sh) 传给项目 launch。配置分工如下：

| 配置 | 作用 |
| --- | --- |
| `project` | ROS domain、Gazebo 端口、RViz 与相机话题。 |
| `stations` | 命名作业站与坐标，两类任务共用。搬运取送站必须存在且不同；`HOME` 为保留名。 |
| `inspection.route` | 巡检站点的访问顺序，例如 `[A, C, B]`；允许重复访问已定义的站点。 |
| `transport_server.ros__parameters.home_x/home_y` | 任务结束后的独立返航坐标，与站点表分开维护。地图原始出生点由场景配置保留。 |
| `photo_directory` / `report_directory` / `history_file` | 巡检照片、报告和统一任务账本的保存位置，位于 `transport_server.ros__parameters` 内。 |

配置在启动时读取。更新站点、路线或返航点后，停止当前运行并重新执行 `./start.sh`。添加 D 等新站点时，只需在 `stations` 定义坐标并在路线中引用；删除站点前先移除其路线引用。增减站点、调整顺序或重复访问均不需要修改 XML 或 C++。

项目启动入口为 `warehouse_mission_manager/launch/project.launch.py`；Stage 3 的 launch 保留仿真场景与课程入口。订单只负责选择类型和搬运取送站；巡检订单不携带取送站字段。

## 执行边界与状态

同一时间只有一个活动任务。新任务排入共享 FIFO；重复请求返回已有记录，类型或取送站冲突返回拒绝结果。

取消执行中的任务时，中心等待旧导航收尾，再释放活动任务位置并处理下一任务。搬运支持暂停和继续；巡检保持原课程规则，对暂停请求明确返回 `UNSUPPORTED_TASK_TYPE`。

账本保存任务类型、输入、状态与结果。重启前仍在执行或取消中的任务进入 `RECOVERY_REQUIRED`，中心等待通过 `/confirm_robot_checked` 核对旧导航、货物与设备状态。已经完成的任务保留原结果；重新提交相同任务号不会开启新一轮巡检。

站点修改后，历史结果仍可保留；已排队的搬运任务如果引用了被移除的站点，会被标记为失败，并记录 `STATION_REMOVED`。

## 资源与产物

导航复用 Nav2，相机图像来自 Gazebo 仿真小车。电量、装卸与充电沿用课程模拟。Stage 3 包保留导航、相机、检查与报告节点及仿真资源，Stage 5 包承载任务中心、搬运与统一派发。

照片与报告写入 `data/` 下的配置目录，任务账本默认保存为 `data/tasks.txt`。启动脚本将终端输出与 ROS 日志归档到 `logs/` 的单次运行目录。历史验证产物单独保存在 `docs/reports/`，对应运行范围见 [验证记录](VALIDATION.md)。
