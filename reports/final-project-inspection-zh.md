# 期末课程项目实验报告：可调用的自主巡检机器人

## 基本信息

- 姓名：ykkkk（临时值，提交前替换）
- 学号：23333（临时值，提交前替换）
- 实验日期：[按实际实验日期填写]
- 环境：Ubuntu 22.04 / ROS 2 Humble / TurtleBot3 Waffle / Gazebo / Nav2
- 工作空间：`~/final_ws`
- 地图：`~/lab3_ws/map.yaml` 与同目录下的 `map.pgm`

## 一、实验目的

实现一个由外部命令行请求驱动的自主巡检机器人。系统接收一次包含多个工位的巡检任务，按顺序通过 Nav2 导航至工位，调用独立工位任务节点执行检查，并通过 Action feedback 汇报进度，最终返回任务开始时的 AMCL 位姿并向客户端返回结果。

系统需要支持状态查询/切换、任务取消、并发请求处理和异常恢复。课程要求实际完成不少于三个工位。

## 二、系统结构

系统由两个 ROS 2 功能包组成：

1. `inspection_interfaces)：定义巡检 Action 和机器人状态 Service。
2. `inspection_robot)：包含调度节点、独立工位任务节点、统一 CLI 客户端和 launch 文件。

### 2.1 节点与通信关系

- CLI Action Client -> `/inspection` -> 调度节点 Action Server。
- CLI Service Client -> `/inspection/status` -> 调度节点状态服务。
- 调度节点 Action Client -> `/navigate_to_pose` -> Nav2。
- 调度节点发布当前工位 -> `/inspection/current_station` -> 工位任务节点。
- 调度节点 Service Client -> `/inspection/perform` -> 工位任务节点。
- TurtleBot3 激光雷达 -> `/scan` -> 工位任务节点。
- 调度节点向 CLI Action Client 发布巡检进度 feedback，并在结束时返回 result。

## 三、自定义接口定义

### 3.1 Action：Inspection.action

完整定义：

```text
# Ordered inspection stations. Names and poses must have the same length.
string[] station_names
geometry_msgs/PoseStamped[] station_poses
---
bool success
string summary
string[] station_results
---
string state
uint32 completed_stations
uint32 total_stations
string current_station
string detail
```

Goal 字段：

| 字段 | 含义 |
|---|---|
| `station_names` | 工位名称数组，按巡检顺序排列 |
| `station_poses` | 与名称数组一一对应的地图坐标目标，类型为 PoseStamped |
| 数量约束 | 至少三个工位，名称数组与位姿数组长度相同 |

Result 字段：

| 字段 | 含义 |
|---|---|
| `success` | 所有工位检查和返回起点均成功时为 true |
| `summary` | 本次任务的整体摘要 |
| `station_results` | 每个工位的检查结果、跳过原因或异常记录 |

Feedback 字段：

| 字段 | 含义 |
|---|---|
| `state` | 当前调度状态 |
| `completed_stations` | 已处理工位数 |
| `total_stations` | 本次任务总工位数 |
| `current_station` | 当前工位名称；返程时为 START |
| `detail` | 当前步骤或结果的说明 |

### 3.2 Service：RobotStatus.srv

完整定义：

```text
# command: query, enable, or disable
string command
---
bool success
string state
bool accepting_tasks
string message
```

Request：

- `query`：查询当前状态。
- `enable`：恢复接收新巡检任务。
- `disable`：停止接收新任务；若当前仍有任务执行则拒绝禁用。

Response：

- `success`：请求是否成功执行。
- `state`：当前状态。
- `accepting_tasks`：当前是否可以接受新任务。
- `message`：可读说明。

## 四、状态机设计

状态至少包括课程要求的五种状态：

| 状态 | 说明 | 转移条件 |
|---|---|---|
| IDLE（空闲） | 没有正在执行的巡检任务 | 收到有效任务且 Nav2 初始位姿可用后进入 NAVIGATING |
| NAVIGATING（前往工位） | 通过 Nav2 的 `navigate_to_pose` 前往当前工位 | 导航成功进入 INSPECTING；导航失败进入 RECOVERING |
| INSPECTING（执行检查） | 调用工位任务节点检查 LaserScan 数据 | 检查结束后进入下一工位的 NAVIGATING；检查失败进入 RECOVERING |
| RECOVERING（异常恢复） | 处理导航失败、服务未就绪或检查失败 | 按配置次数重试；耗尽后记录失败/跳过并继续后续工位 |
| RETURNING（返回） | 导航回任务开始时保存的 AMCL 位姿 | 返程成功或失败后结束任务并回到 IDLE |

另有 DISABLED 状态表示调度器已禁用接单。状态服务的 enable/disable 操作同样记录状态变化。

### 4.1 并发策略

采用“拒绝第二个任务”的策略。调度节点在 Action goal 回调中使用互斥状态锁检查活动任务标志。第一个任务被接受后立即占用任务标志；任务执行期间收到第二个 goal 时明确拒绝，不创建第二个 Nav2 控制流程。任务正常结束、取消或异常退出时，在 finally 路径释放任务标志。

### 4.2 取消策略

CLI 的 cancel 子命令通过 ROS 2 Action 标准取消服务请求取消当前巡检 Action。调度节点接受取消后，检查当前 Nav2 goal 的取消请求并调用 Nav2 goal handle 的 cancel 方法；收到取消后终止巡检 Action，记录取消结果并释放任务标志，最终回到 IDLE（若已禁用则回到 DISABLED）。

### 4.3 异常恢复策略

- Nav2 服务不可用、goal 被拒绝、导航失败或超时：进入 RECOVERING，最多重试 `recovery_attempts` 次；仍失败则记录该工位跳过并继续下一工位。
- 工位任务服务未就绪、响应超时或 LaserScan 数据无效/过期：进入 RECOVERING，按相同策略重试；仍失败则记录检查失败并继续。
- 返程失败：记录返程异常，任务结果标记为失败。
- 缺少 AMCL 初始位姿：拒绝接收任务，避免无法执行返程。

每次状态变化均以 `[STATE]` 前缀写入调度节点日志，可以据此还原任务状态序列。

## 五、工位检查内容

工位任务节点独立运行，订阅 `/scan` 并提供标准服务 `/inspection/perform`。收到检查请求后：

1. 检查是否收到过 LaserScan。
2. 检查最近一帧数据是否在设定超时时间内（默认 2.0 秒）。
3. 统计处于 `range_min` 与 `range_max` 之间的有限有效采样数。
4. 有效采样不少于默认阈值 10 时检查通过，并返回有效采样数和最近障碍距离；否则返回失败原因。

调度节点每到达一个工位调用一次该服务，并把服务返回内容记录到任务结果中。

## 六、构建与运行步骤

详细终端命令见 `final_ws/README.md`。实际运行按以下顺序：

1. 启动 Gazebo 中的 TurtleBot3 Waffle。
2. 使用 `~/lab3_ws/map.yaml` 启动 Nav2。
3. 在 RViz 中通过 2D Pose Estimate 设置初始位姿，等待 AMCL 与 Nav2 激活。
4. 启动 `ros2 launch inspection_robot inspection.launch.py`。
5. 运行 `ros2 run inspection_robot inspection_cli status query` 查询状态。
6. 根据真实地图选择至少三个可达工位坐标，运行 CLI submit 命令。
7. 另开终端运行 `ros2 run inspection_robot inspection_cli cancel` 验证外部取消。
8. 保存调度节点日志、客户端 feedback/result、RViz/Gazebo 截图。

## 七、测试与结果记录

> 以下结果必须在 GitHub Actions 和/或课程 Ubuntu 22.04 环境实际运行后填写。当前报告不预填虚构的成功数据。

| 测试项目 | 预期结果 | 实际结果 |
|---|---|---|
| ROS 2 colcon 构建 | 两个功能包构建成功 | [待验证] |
| 接口生成 | Inspection Action 与 RobotStatus Service 可被 ros2 interface show 读取 | [待验证] |
| CLI 参数检查 | 接受至少三个有效工位，拒绝少于三个/非有限坐标 | [待验证] |
| 状态查询与切换 | query、enable、disable 返回正确状态 | [待验证] |
| 三工位导航 | Nav2 实际到达三个工位 | [待验证] |
| 工位检查 | 每个工位返回 LaserScan 检查结果 | [待验证] |
| Feedback / Result | 客户端收到每站进度和最终汇总 | [待验证] |
| 返回起点 | 所有工位处理后回到开始时 AMCL 位姿 | [待验证] |
| 并发请求 | 第二个任务被明确拒绝 | [待验证] |
| 外部取消 | 当前 Nav2 goal 停止，调度器回到 IDLE 并可接收新任务 | [待验证] |
| 异常恢复 | 导航或检查异常被记录，后续工位继续执行 | [待验证] |

### 7.1 状态序列日志

[将实际运行中的 `[STATE]` 日志粘贴到此处，至少包含 IDLE、NAVIGATING、INSPECTING、RECOVERING（如发生异常）、RETURNING 和最终 IDLE。]

### 7.2 运行截图

- 图 1：Gazebo 中 TurtleBot3 与巡检环境。
- 图 2：RViz 中初始位姿及 Nav2 地图。
- 图 3：机器人到达工位 A。
- 图 4：机器人到达工位 B。
- 图 5：机器人到达工位 C。
- 图 6：CLI feedback 与 result。
- 图 7：取消任务后状态回到 IDLE。
- 图 8：状态日志与检查结果。

## 八、结论

本项目实现了基于 ROS 2 Action/Service 的巡检任务接口设计，并在代码结构上将任务调度、Nav2 导航、工位检查和命令行客户端解耦。调度节点采用单任务串行策略，提供状态记录、取消、并发拒绝、异常重试和返回初始位姿的流程。

最终结论应以真实三工位 Gazebo/Nav2 运行、自动化测试结果和现场截图为依据。课程附加选做项目（工位精对准或强化学习 LaserScan 避障）尚需另行选择、开发和验证；不能将基础 LaserScan 检查功能等同于该 15% 选做项目。
