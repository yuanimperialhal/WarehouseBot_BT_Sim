# 统一任务中心验证

## 2026-11-28 · 可配置站点与巡检路线

使用首页的 A、B、C 坐标，启动 Gazebo 小车、Nav2 和项目任务中心。巡检按 A → C → B 各拍一张照片后返航，队列中的搬运随后从 C 取货、在 A 卸货并返航。两张订单均返回 `SUCCEEDED`。[任务日志摘录](reports/route-gazebo.txt)

| 检查 | 结果 |
| --- | --- |
| 仿真相机与报告 | 三张 JPEG 均可解码为 320 × 240。报告逐项记录 A、C、B 与对应路径。[A 点](reports/route-inspection-A.jpg) · [C 点](reports/route-inspection-C.jpg) · [B 点](reports/route-inspection-B.jpg) · [原始报告](reports/route-inspection.txt) |
| 配置与账本 | 8 项配置检查与 1 项任务模型检查通过，覆盖重复键、非法坐标、未知站点、场景坐标同步、旧配置、删点后的排队单与历史单。[CTest 输出](reports/route-config-and-model.txt) |
| 统一任务集成 | 9 项通过，含单点 C、重复路线 C → A → C、每次拍照独立保存、搬运取送 C，以及拒绝已删除的 B。[JUnit](reports/route-unified-tasks.xml) |
| 课程搬运回归 | 23 项通过，覆盖搬运、低电量、重试与暂停。[JUnit](reports/route-transport-regressions.xml) |

仿真验证使用独立 ROS 域 108 和 Gazebo 端口 11438，关闭 RViz，通过项目的一键脚本启动。原始报告里的临时绝对路径是验证当时的输出目录，照片副本见表格。地图标记的标签与坐标另由配置测试核对。

在正式项目目录执行 `./start.sh --build-only`，两个包构建通过。随后从正式安装加载项目 launch，并重新运行单点 C 和重复路线 C → A → C 两项集成用例，均通过。

## 2026-11-27 · 固定 A/B 路线的迁移基线

该次验证以 Stage 5 TaskManager 为中心，一次启动后接收搬运和巡检两类任务；旧的 YAML 模式切换已移除。

| 检查 | 结果 | 证据 |
| --- | --- | --- |
| 正式项目目录 `./start.sh --build-only` | 两个包构建成功，32.6 秒 | [输出](reports/unified-actual-build.txt) |
| 原搬运、低电量、重试与暂停回归 | 23/23 通过，119.60 秒 | [JUnit](reports/unified-regressions.xml) |
| 统一任务集成 | 7/7 通过，34.59 秒 | [JUnit](reports/unified-tasks.xml) |
| 任务类型与账本 | 1 项 C++ 测试通过，含混合 FIFO、类型冲突、v1 读取升级、巡检结果重启保留及无效类型拒绝 | [输出](reports/unified-model.txt) |
| 原拍照节点 | 5/5 通过 | [输出](reports/unified-photo.txt) |
| 原巡检配置回归 | 5/5 通过 | [输出](reports/unified-config.txt) |
| Gazebo/Nav2 同一中心实跑 | 搬运成功 → 排队巡检成功，合计 95.675 秒；重复巡检返回原结果、未重拍；没有独立 `behavior_tree_runner` 节点 | [结果](reports/unified-gazebo.json)、[日志](reports/unified-gazebo.txt) |
| 真实相机产物 | 两张 320×240 JPEG 可解码，报告含对应照片路径 | [A 照片](reports/unified-inspection-A.jpg)、[B 照片](reports/unified-inspection-B.jpg)、[报告](reports/unified-inspection-report.txt) |

7 项统一任务集成覆盖：混合 FIFO 与导航不重叠、真实 JPEG 和重复提交、跨任务类型冲突及输入校验、取消后等待导航终态、无相机失败返航、明确拒绝巡检暂停，以及重启后重放已有结果。

原 MoveRobot、TakePhoto、CheckStation、TraceTask 和报告函数保持原课程实现；43/56 个迁移来源文件内容完全一致，其余差异见 [course_changes.diff](course_changes.diff)。新增文件为巡检宿主、薄派发层与必要测试，原 `stages/` 没有改动。

上述为选定的 41 项测试检查，不等于所有课程历史测试都兼容当前入口。未运行 100 次循环或 2 小时稳定性检查。搬运保留暂停/继续；原巡检没有暂停规则，中心对此返回 `UNSUPPORTED_TASK_TYPE`，巡检取消已验证。

集成测试与 Gazebo 先在临时准备目录运行，随后相同源码部署到正式目录并重新构建。证据中的 `/tmp/behavior_tree_unified` 是当时真实测试输出路径，不是产品依赖；照片和报告副本已保存在本目录。Gazebo 使用域 117、端口 11417、关闭 RViz；结束后向本次 launch 发送 SIGINT，返回 0。

前一阶段的 `photo-tests.log`、`gazebo-inspection.json` 等文件是迁移基线记录；以上 `unified-*` 文件对应当时的统一任务中心。此前偏离要求的重写项目及临时副本已删除。

复现选定回归：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ctest --test-dir build/warehouse_mission_manager -R '^unified_task_types$' --output-on-failure
ctest --test-dir build/behavior_tree_ros -R '^ros_photo_' --output-on-failure
/usr/bin/python3 src/behavior_tree_ros/tests/test_inspection_launch.py
ROS_DOMAIN_ID=116 /usr/bin/python3 -m pytest -q src/warehouse_mission_manager/tests/test_unified_tasks.py
ROS_DOMAIN_ID=118 /usr/bin/python3 -m pytest -q \
  src/warehouse_mission_manager/tests/test_lesson36_charge.py \
  src/warehouse_mission_manager/tests/test_lesson36_recovery.py \
  src/warehouse_mission_manager/tests/test_lesson37_pause.py
```
