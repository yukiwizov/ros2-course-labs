# 期末课程项目交付说明：可调用的自主巡检机器人

## 1. 项目定位与要求对应

本次期末项目的主交付对象是 `final_ws/src/` 中的自主巡检系统，不是此前 11 月 27 日的视觉 Follow-bot。旧实验保留在原目录中，作为课程前置实验与技术基础。

项目运行环境：Ubuntu 22.04、ROS 2 Humble、TurtleBot3 Waffle、Gazebo、Nav2，以及课程前序实验生成的 `~/lab3_ws/map.yaml` 和 `map.pgm`。

核心闭环：命令行客户端提交包含至少三个工位的 Action goal；调度节点依次通过 Nav2 的 `/navigate_to_pose` 到达工位；每个工位调用独立检查服务；feedback 持续回报进度；完成后返回任务开始时的 AMCL 位姿并返回 result。

## 2. 本分支新增实现

### 2.1 接口包：`inspection_interfaces`

位置：`final_ws/src/inspection_interfaces/`

- `action/Inspection.action`
  - Goal：`station_names` 与 `station_poses`，分别表示有序工位名称和地图坐标，长度必须相同且不少于 3。
  - Feedback：当前状态、已完成工位数、总工位数、当前工位、执行细节。
  - Result：整体成功标志、任务摘要、逐工位检查/异常结果。
- `srv/RobotStatus.srv`
  - Request：`query`、`enable`、`disable)。
  - Response：操作结果、当前状态、是否接受新任务、说明信息。

### 2.2 机器人包：`inspection_robot`

位置：`final_ws/src/inspection_robot/`

- `scheduler.py)：唯一任务调度与 Action 服务端；通过 Nav2 ActionClient 导航；串行调用工位检查；处理取消、并发拒绝和异常重试；记录状态转移。
- `station_task.py)：独立工位检查节点，订阅当前工位名称与 `/scan)，通过 `/inspection/perform` 服务检查 LaserScan 新鲜度和有效采样数，返回检查结果。
- `cli.py)：统一命令行客户端，支持 `submit`、`status query/enable/disable)、`cancel`。
- `launch/inspection.launch.py)：同时启动调度节点和独立工位任务节点，并启用 Gazebo 仿真时钟。

### 2.3 调度策略

- 并发策略：拒绝第二个同时到达的巡检任务；不排队、不抢占，防止多个任务同时驱动底盘。
- 取消策略：客户端调用 ROS 2 Action 标准 cancel service；调度节点取消当前 Nav2 goal，任务结束后释放活动任务锁并回到 IDLE。
- 导航异常：进入 RECOVERING，按参数 `recovery_attempts` 重试；重试仍失败则记录跳过该工位并继续后续工位。
- 检查异常：进入 RECOVERING，重试检查；仍失败则记录失败并继续。
- 返回策略：任务开始时保存 AMCL 初始位姿，所有工位处理完后通过 Nav2 返回该位姿。
- 安全前提：没有收到 AMCL 初始位姿时拒绝任务；任务取消时先请求取消活动 Nav2 目标。

## 3. 状态机

| 状态 | 含义 | 主要转移条件 |
|---|---|---|
| IDLE | 空闲，等待新任务 | 接受有效 Action goal 后进入 NAVIGATING |
| NAVIGATING | Nav2 前往当前工位 | 到达后进入 INSPECTING；失败进入 RECOVERING |
| INSPECTING | 调用独立工位检查服务 | 完成后前往下一工位；失败进入 RECOVERING |
| RECOVERING | 导航或检查异常恢复 | 重试；耗尽后记录结果并继续后续工位 |
| RETURNING | 返回任务开始时的 AMCL 位姿 | 返回完成或失败后结束任务 |
| DISABLED | 通过状态服务禁用接单 | enable 后恢复 IDLE |

每次状态转移均使用 `[STATE]` 前缀写入调度节点日志。取消路径最终回到 IDLE（若此前已禁用则回到 DISABLED）。

## 4. 构建与运行

完整命令见 [final_ws/README.md](../final_ws/README.md)。核心顺序：

1. 启动 TurtleBot3 Gazebo。
2. 使用课程地图启动 Nav2。
3. 在 RViz 中通过 2D Pose Estimate 设置初始位姿，等待 AMCL 和 Nav2 激活。
4. 启动 `inspection_robot` launch 文件。
5. 用 CLI 查询状态并提交至少三个工位的巡检任务。
6. 通过另一终端运行 `inspection_cli cancel` 验证取消路径。

工位坐标必须根据真实课程地图选取可达位置，不得把示例坐标或未运行的模拟数据当作现场实验结果。

## 5. 自动化验证

- `.github/workflows/final-project-build.yml`：构建两个 ROS 2 包、检查 Python 语法、展示生成接口并运行 CLI 坐标解析 smoke test。
- `.github/workflows/final-project-nav2-integration.yml`：使用此前 Gazebo mapping workflow 生成的真实地图，在 Gazebo + Nav2 中运行三工位巡检、返回起点、状态服务、并发拒绝和外部取消测试。
- `scripts/ci_gazebo_inspection.sh`：集成运行入口，输出日志、地图、截图和指标到 `/tmp/inspection_evidence/`。
- `scripts/smoke_test_inspection_cli.py`：验证工位参数格式、工位数量、坐标有限性和姿态四元数。

**验证边界：** 新增代码已经推送到 `final-project)，但在 GitHub Actions 对应 workflow 完成并取得结果前，不把构建或真实 Gazebo/Nav2 闭环标记为通过。CI 使用的地图 artifact 有保留期限；个人复现仍以课程电脑上的真实 `~/lab3_ws/map.yaml` 为准。

## 6. 附加选做（15%）

课程要求从“工位精对准”或“基于强化学习的 LaserScan 避障策略”中选择一项。当前主干先完成必做闭环；这两项尚未计入已完成成果，后续需明确选择并独立验证，不能把工位 LaserScan 数据检查误称为强化学习避障。

## 7. 提交包清单

最终压缩包按“学号+姓名”命名，至少包含：

1. `final_ws/src/` 整个源码目录（不含 build、install、log）。
2. 中文实验报告：`reports/final-project-inspection-zh.md)。
3. 启动说明：`final_ws/README.md)。
4. 三工位巡检的 Gazebo/RViz 截图、Action feedback/result、状态序列日志。
5. 取消、并发拒绝、异常恢复和返回起点的验证日志。
6. 如选择附加选做，包含对应源码、参数/训练记录和验证证据。

姓名：`ykkkk`（临时值）；学号：`23333`（临时值）。提交前按实际信息替换。现场实验日期、真实坐标、截图和结果必须按实际运行记录填写。
