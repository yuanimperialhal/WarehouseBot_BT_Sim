<div align="center">

<img src="docs/warehouse-cover.png" width="100%" alt="TurtleBot3 Waffle 小车封面插画，右侧是基于仿真地图绘制的 A、C、B 巡检路线" />

# Behavior Tree Project

**基于 ROS 2 与行为树的仓库小车任务中心**

一台小车按单搬运货物，也能沿指定路线逐站拍照。任务完成后，可按任务号查回照片和巡检报告。

**技术栈**

<p>
  <img src="https://img.shields.io/badge/C%2B%2B-17-3674A5?style=for-the-badge" alt="C++17" />
  <img src="https://img.shields.io/badge/ROS_2-Humble-3A547C?style=for-the-badge" alt="ROS 2 Humble" />
  <img src="https://img.shields.io/badge/BehaviorTree.CPP-3.8-6556A5?style=for-the-badge" alt="BehaviorTree.CPP 3.8" />
  <img src="https://img.shields.io/badge/%E5%AF%BC%E8%88%AA-Nav2-186B74?style=for-the-badge" alt="Nav2 导航" />
  <img src="https://img.shields.io/badge/%E4%BB%BF%E7%9C%9F-Gazebo_Classic-9B6225?style=for-the-badge" alt="Gazebo Classic 仿真" />
</p>

**项目技能**

<p>
  <a href="src/warehouse_mission_manager/include/warehouse_mission_manager/task_manager.hpp"><img src="https://img.shields.io/badge/%E4%BB%BB%E5%8A%A1%E8%B0%83%E5%BA%A6-FIFO_%E9%98%9F%E5%88%97-44678E?style=flat-square" alt="任务调度 · FIFO 队列" /></a>
  <a href="src/warehouse_mission_manager/include/warehouse_mission_manager/mission_executor.hpp"><img src="https://img.shields.io/badge/%E8%A1%8C%E4%B8%BA%E6%A0%91-%E4%BB%BB%E5%8A%A1%E5%88%86%E6%B4%BE-6556A5?style=flat-square" alt="行为树 · 任务分派" /></a>
  <a href="src/warehouse_mission_manager/trees/inspection_route.xml"><img src="https://img.shields.io/badge/%E7%9B%B8%E6%9C%BA%E5%B7%A1%E6%A3%80-%E5%88%B0%E7%AB%99%E6%8B%8D%E7%85%A7-286E6E?style=flat-square" alt="相机巡检 · 到站拍照" /></a>
  <a href="docs/ARCHITECTURE.md#执行边界与状态"><img src="https://img.shields.io/badge/%E4%BB%BB%E5%8A%A1%E6%81%A2%E5%A4%8D-%E6%8C%81%E4%B9%85%E5%8C%96%E8%B4%A6%E6%9C%AC-526AA0?style=flat-square" alt="任务恢复 · 持久化账本" /></a>
</p>

[快速开始](#快速开始) · [提交任务](#提交任务) · [配置站点与路线](#配置站点与路线) · [架构说明](docs/ARCHITECTURE.md) · [验证记录](docs/VALIDATION.md)

</div>

![统一任务中心架构：搬运与巡检共用队列、站点配置和任务账本](docs/architecture.png)

项目将课程 Stage 5 的任务管理与仓库搬运、Stage 3 的导航与巡检拍照接入同一个任务中心。启动一次，通过每张订单的 `task_type` 选择搬运或巡检；两类任务共用输入校验、任务号去重、FIFO 队列与持久化账本，同一时间执行一张任务。

站点坐标集中维护，搬运从站点表选择取送位置，巡检按配置路线逐站拍照。修改 YAML 后重新启动，即可使用新的站点和路线。

## 项目能做什么

| 能力 | 项目行为 |
| --- | --- |
| 仓库搬运 `transport` | 前往取货站 → 模拟装载 → 前往交货站 → 模拟卸载 → 返航。取送位置是站点表中不同的两个站点。 |
| 巡检拍照 `inspection` | 按 `inspection.route` 依次导航、拍照 → 返航 → 保存报告。路线可以增减站点、调整顺序，也允许重复访问。 |
| 统一任务管理 | 一个 Action 入口、一个任务号空间、一个 FIFO 队列；一个活动任务，最多五个等待任务。 |
| 执行过程管理 | 搬运保留有限导航重试、低电量处理、暂停和继续；两类任务均支持 Action 取消。 |
| 结果与记录 | 保存任务状态、巡检照片与报告；启动日志按运行归档。重启后的中断任务进入核对状态。 |

项目使用 Nav2 完成导航，使用 Gazebo 小车的相机图像拍照；电量、装卸与充电沿用课程的模拟实现。核心工作是任务组织、执行衔接与状态管理。

## 快速开始

运行环境：Ubuntu 22.04、ROS 2 Humble、BehaviorTree.CPP 3.8、Nav2、Gazebo Classic、TurtleBot3、cv_bridge / OpenCV、colcon 和 Python PyYAML。已有 ROS 2 环境下，在项目根目录安装包声明的依赖：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

在项目根目录启动：

```bash
./start.sh
```

脚本加载环境、增量构建两个包，然后启动仿真场景、Nav2 和统一任务中心。等待 Nav2 完成初始化后，再提交任务。按 `Ctrl+C` 退出。

```bash
./start.sh --build-only                              # 只构建
./start.sh --config src/warehouse_mission_manager/config/project.yaml
```

## 提交任务

在第二个终端进入项目根目录并加载环境。`ROS_DOMAIN_ID` 应与主配置的 `project.domain_id` 一致；默认值为 `83`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=83
```

**搬运：从 A 取货，送往 B。**

```bash
ros2 action send_goal /transport_task warehouse_mission_manager/action/Transport \
  "{task_id: T001, task_type: transport, pickup_station: A, dropoff_station: B}" \
  --feedback
```

**巡检：按 YAML 中的路线执行，例如 A → C → B。**

```bash
ros2 action send_goal /transport_task warehouse_mission_manager/action/Transport \
  "{task_id: I001, task_type: inspection}" \
  --feedback
```

巡检不填写 `pickup_station` 和 `dropoff_station`。两类任务可以从不同终端提交，进入同一个队列；反馈包含任务号、状态和当前步骤。`task_type` 留空时兼容原搬运请求。

任务号用于去重：同号、同类型、同取送站的请求返回已有任务状态或结果；同号但类型或取送站不同会被拒绝。**执行新一轮任务时请使用新的 `task_id`**，修改路线后也一样。

## 配置站点与路线

编辑 [项目主配置](src/warehouse_mission_manager/config/project.yaml) 中的以下字段。站点的 `x`、`y` 使用 Nav2 的 `map` 坐标系，单位为米。

```yaml
stations:
  A: {x: 1.5, y: -0.55}
  B: {x: -1.0, y: -0.5}
  C: {x: 0.5, y: 1.0}

inspection:
  route: [A, C, B]

transport_server:
  ros__parameters:
    home_x: -2.0
    home_y: -0.5
    photo_directory: data/photos
    report_directory: data/reports
    history_file: data/tasks.txt
```

- **增加站点**：在 `stations` 中添加 D 及其地图坐标，再将 D 加入 `inspection.route`；搬运也可以选 D 作为取货或交货站。
- **移除站点**：从 `stations` 删除前，先移除路线中的引用，并确保新搬运单不再引用该站点。
- **调整路线**：只改 `inspection.route`，例如 `[B, A]`，或包含重复访问的 `[A, C, A]`。路线中的站点须已在表中定义。
- **独立返航点**：`HOME` 是保留名，不加入作业站点表；`home_x` / `home_y` 单独定义任务返航坐标，地图原始出生点由场景配置保留。
- `project` 段配置 ROS domain、Gazebo 端口、RViz 和相机话题。相对数据路径以项目根目录为基准。

**停止当前运行 → 修改 YAML → 重新执行 `./start.sh`。** 增减站点与调整巡检路线无需修改 XML 或 C++。配置在启动时加载；提交订单时选择任务类型。新增或移动站点后，确认其坐标在当前地图中可达。

## 暂停、取消与恢复

正在执行的搬运任务支持暂停和继续：

```bash
ros2 service call /set_transport_paused warehouse_mission_manager/srv/SetTransportPaused \
  "{task_id: T001, paused: true}"

ros2 service call /set_transport_paused warehouse_mission_manager/srv/SetTransportPaused \
  "{task_id: T001, paused: false}"
```

巡检保留原课程的执行规则，暂停服务对此返回 `UNSUPPORTED_TASK_TYPE`。两类任务通过 ROS 2 Action 客户端持有的 goal handle 取消，例如调用 `cancel_goal_async()`；请求受理后，等待服务端完成导航收尾并返回终态。

进程中断后，未完成的任务可能进入 `RECOVERY_REQUIRED`。核对旧导航、货物与设备状态后，再通过 `/confirm_robot_checked` 确认；相关状态处理见 [架构说明](docs/ARCHITECTURE.md)。

## 运行产物

| 位置 | 内容 |
| --- | --- |
| `data/photos/` | 巡检照片，按站点存放。 |
| `data/reports/` | 巡检结果与照片路径。 |
| `data/tasks.txt` | 两类任务共用的持久化账本。 |
| `logs/<本次运行>/console.log` | 本次启动的终端输出。 |
| `logs/<本次运行>/ros/` | 本次运行的 ROS 日志。 |

本轮巡检路线为 **A → C → B**。点击照片可查看原图。

| A 点 | C 点 | B 点 |
| :---: | :---: | :---: |
| <a href="docs/reports/route-inspection-A.jpg"><img src="docs/reports/route-inspection-A.jpg" width="240" alt="A 点巡检相机照片"></a> | <a href="docs/reports/route-inspection-C.jpg"><img src="docs/reports/route-inspection-C.jpg" width="240" alt="C 点巡检相机照片"></a> | <a href="docs/reports/route-inspection-B.jpg"><img src="docs/reports/route-inspection-B.jpg" width="240" alt="B 点巡检相机照片"></a> |

[查看本轮巡检报告](docs/reports/route-inspection.txt) · [查看运行与验证记录](docs/VALIDATION.md)

## 代码从哪里来

```text
.
├── start.sh
├── src/
│   ├── warehouse_mission_manager/       # Stage 5 任务管理、搬运与统一派发
│   │   ├── config/project.yaml         # 项目主配置
│   │   ├── launch/project.launch.py    # 统一项目启动入口
│   │   ├── action/Transport.action     # 两类任务共用的 Action
│   │   ├── include/                    # TaskManager 与任务执行器
│   │   ├── trees/                      # 搬运树与巡检路线树
│   │   └── tests/
│   └── behavior_tree_ros/              # Stage 3 导航、相机与巡检节点
│       ├── launch/                     # 仿真场景与课程入口
│       ├── config/                     # 导航、场景等资源
│       └── tests/
├── docs/                               # 架构、迁移对照与验证记录
├── data/                               # 运行生成的任务与巡检产物
└── logs/                               # 运行生成的日志
```

Stage 3 提供导航、拍照、检查与报告节点，Stage 5 提供任务队列、账本、搬运执行与恢复流程。统一派发层根据每张订单选择执行器；两类任务共享一个任务中心。原课程代码的来源和接入改动见 [迁移对照](docs/MIGRATION.md)，测试范围与实际运行证据见 [验证记录](docs/VALIDATION.md)。

项目以单机器人、已知地图与仿真场景为范围。构建产物、运行日志、照片和任务账本不纳入版本管理。当前包元数据中的许可字段仍待补齐。
# Warehouse-Mission-Control-C-Behavior-Trees-for-Transport-and-Photo-Inspection
