# 从课程代码到仓库小车项目

Stage 5 的任务中心持有队列和账本，同一时间将一张订单交给行为树。搬运、巡检分别保留课程中的执行步骤，共用 Stage 3 的导航动作。项目源码在当前目录内，构建不依赖上级课程目录。

| 来源 | 项目中可直接核对的位置 | 在项目里负责什么 |
| --- | --- | --- |
| Stage 3 原动作 | [MoveRobot](../src/behavior_tree_ros/src/move_robot.cpp)、[TakePhoto](../src/behavior_tree_ros/src/take_photo.cpp)、[CheckStation](../src/behavior_tree_ros/src/check_station.cpp)、[TraceTask](../src/behavior_tree_ros/include/behavior_tree_ros/trace_task.hpp) | 导航、到站拍照、巡检前检查与节点跟踪。这四个动作的实现沿用课程源码。 |
| Stage 5 原搬运流程 | [搬运树](../src/warehouse_mission_manager/trees/transport_tree.xml)、[搬运执行器](../src/warehouse_mission_manager/include/warehouse_mission_manager/transport_executor.hpp) | 原有的取货、送货、模拟装卸、返航、低电量与重试流程。执行器从共享站点表读取本单的取送坐标。 |
| Stage 5 任务管理 | [TaskManager](../src/warehouse_mission_manager/include/warehouse_mission_manager/task_manager.hpp)、[Action 服务端](../src/warehouse_mission_manager/src/transport_server.cpp) | 沿用排队、去重、持久化和恢复规则，增加任务类型以及按配置站点接单。原 v1 账本按搬运记录读取，保存时使用带类型的 v2。 |
| 统一执行接入 | [MissionExecutor](../src/warehouse_mission_manager/include/warehouse_mission_manager/mission_executor.hpp)、[InspectionExecutor](../src/warehouse_mission_manager/include/warehouse_mission_manager/inspection_executor.hpp) | 按订单类型驱动对应的树。巡检宿主复用 Stage 3 的节点，在取消或结束时等待旧导航收尾，再释放车辆。 |
| 可配置的巡检路线 | [巡检树](../src/warehouse_mission_manager/trees/inspection_route.xml)、[报告实现](../src/behavior_tree_ros/src/mission_report.cpp) | 逐项调用原先的到点拍照子树。报告按访问次序记录照片，可区分两次到同一站，保留原 A/B 结果字段。 |
| 项目配置与启动 | [项目 YAML](../src/warehouse_mission_manager/config/project.yaml)、[项目 launch](../src/warehouse_mission_manager/launch/project.launch.py)、[启动脚本](../start.sh) | 从一份点位表给两类任务和地图标记提供坐标，启动小车场景、任务中心并按次保存日志。 |

课程里的独立巡检入口仍在 `behavior_tree_ros`，用于回顾原课程和做回归。日常运行从项目根目录执行 `./start.sh`，两类任务都提交给 `/transport_task`。

## 逐文件核对

[迁移清单](course_sources.json) 列出 56 个课程来源文件、项目内的对应路径、两侧的 SHA-256 以及是否完全相同。[课程源码差异](course_changes.diff) 给出这些文件相对课程的实际改动。新增的项目入口、执行接入和路线逻辑见上表。
