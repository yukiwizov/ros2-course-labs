# 期末课程项目实验报告：可调用的自主巡检机器人

## 基本信息

- 姓名：ykkkk（提交前核对）
- 学号：23333（提交前核对）
- 实验日期：2026-12-16（GitHub Actions 仿真验证日期；提交前核对）
- 验收记录：核心必做与选做精对准曾在 GitHub Actions run `49712481853`（提交 `4677cec`）完整通过；后续相同控制器代码的复测 run `49715051436` 因 Nav2 导航超时未完成三站流程，跨轮稳定性仍需复核。当前分支提交 `bc70c441` 的 `docking.py` 与通过版本使用相同 Git blob。
- 环境：Ubuntu 22.04 / ROS 2 Humble / TurtleBot3 Waffle Pi / Gazebo Classic / Nav2
- 工作空间：`~/final_ws`
- 地图：仓库内 `final_ws/maps/course_map.yaml` 与 `course_map.pgm.gz.b64`（本地复现时可替换为课程实测地图）

## 一、实验目的

实现一个由外部命令行请求驱动的自主巡检机器人。系统接收一次包含多个工位的巡检任务，按顺序通过 Nav2 到达各工位附近，使用 RGB 相机识别黄色停靠标记并进行视觉精对准，只有对准稳定后才调用独立工位任务节点执行 LaserScan 检查。任务执行期间通过 Action feedback 汇报进度，所有工位处理后返回任务开始时的 AMCL 位姿并向客户端返回 result。

系统还需支持状态查询/切换、任务取消、并发请求处理和异常恢复。课程要求实际完成不少于三个工位。15% 选做选择“工位精对准”，不选择强化学习避障。

## 二、系统结构

系统由两个 ROS 2 功能包组成：

1. `inspection_interfaces`：定义巡检 Action、状态 Service 和视觉停靠 Service。
2. `inspection_robot`：包含调度节点、视觉停靠节点、独立工位任务节点、统一 CLI 客户端和 launch 文件。

### 2.1 节点与通信关系

- CLI Action Client -> `/inspection` -> 调度节点 Action Server。
- CLI Service Client -> `/inspection/status` -> 调度节点状态服务。
- 调度节点 Action Client -> `/navigate_to_pose` -> Nav2。
- 调度节点 DockStation Client -> `/inspection/dock` -> 视觉停靠节点。
- RGB 相机 -> `/camera/image_raw` -> 视觉停靠节点。
- 激光雷达 -> `/scan` -> 视觉停靠安全监测与工位检查节点。
- 视觉停靠节点 -> `/cmd_vel` -> TurtleBot3 底盘。
- 调度节点发布当前工位 -> `/inspection/current_station` -> 工位任务节点。
- 调度节点 Service Client -> `/inspection/perform` -> 工位任务节点。
- 调度节点向 CLI Action Client 发布 feedback，并在结束时返回 result。

控制权顺序为：Nav2 导航完成并结束当前 goal 后，视觉停靠节点才开始发布微调速度；停靠服务返回成功并发布零速度后，调度节点才调用工位检查服务。这样避免 Nav2 与视觉控制器同时驱动底盘。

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
- `station_names`：工位名称数组，按执行顺序排列。
- `station_poses`：与名称数组一一对应的地图坐标目标。选做精对准时，这些位姿应是黄色标记前方约 1.0 m 的预停靠位姿，而不是标记中心。
- 数量约束：至少三个工位，名称数组与位姿数组长度相同，名称非空且不重复。

Result 字段：
- `success`：所有工位对准、检查以及返回起点均成功时为 true。
- `summary`：本次任务整体摘要。
- `station_results`：每个工位的停靠、检查结果或异常记录。

Feedback 字段：
- `state`：当前调度状态，包括 NAVIGATING、DOCKING、INSPECTING 等。
- `completed_stations`：已处理工位数。
- `total_stations`：任务总工位数。
- `current_station`：当前工位名称；返程时为 START。
- `detail`：当前步骤或结果说明。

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

Request 的 `query`、`enable`、`disable` 分别用于查询状态、恢复接单和停止接收新任务。Response 返回操作结果、当前状态、是否可接收新任务以及可读说明。执行中不允许 disable，以免中断正在运行的控制流程。

### 3.3 Service：DockStation.srv

完整定义：

```text
# Request: align with a yellow visual marker at the station's map-frame heading.
string station_name
float32 target_yaw
---
bool success
float32 lateral_error
float32 area_error
float32 angle_error_deg
uint32 iterations
string message
```

- `station_name`：当前需要对准的工位名称。
- `success`：只有误差连续若干帧进入阈值时才为 true。
- `lateral_error`：图像中黄色标记中心相对画面中心的归一化横向偏差。
- `area_error`：目标面积占比减去当前检测面积占比，用于估计前后距离误差。
- `target_yaw`：该工位预停靠位姿的 map-frame 目标朝向。
- `angle_error_deg`：目标朝向减去当前 AMCL 朝向得到的有符号偏航误差（角度制）。
- `iterations`：微调循环处理的有效图像帧数。
- `message`：成功、超时、取消或安全停止的原因。

## 四、必做任务调度与状态机

| 状态 | 含义 | 转移条件 |
|---|---|---|
| IDLE | 空闲，等待任务 | 接受有效 Action goal 后进入 NAVIGATING |
| NAVIGATING | Nav2 前往预停靠位姿 | 到达后进入 DOCKING；失败进入 RECOVERING |
| DOCKING | 视觉识别黄色标记并微调 | 偏差连续稳定进入阈值后进入 INSPECTING；标记丢失、相机超时、近障碍或微调超时进入 RECOVERING |
| INSPECTING | 调用独立工位检查服务 | 检查完成后前往下一工位；检查失败进入 RECOVERING |
| RECOVERING | 导航、对准或检查异常恢复 | 按配置次数重试；耗尽后记录失败/跳过并继续后续工位 |
| RETURNING | 导航回任务开始时的 AMCL 位姿 | 返程成功或失败后结束任务并回到 IDLE |
| DISABLED | 调度器禁用接单 | enable 后恢复 IDLE |

### 4.1 并发策略

采用拒绝第二个任务的策略。调度节点在 Action goal 回调中使用状态锁检查活动任务标志。第一个任务被接受后立即占用任务标志；任务执行期间收到第二个 goal 时明确拒绝，不创建第二个底盘控制流程。任务正常结束、取消或异常退出时，在 finally 路径释放任务标志。

### 4.2 取消策略

CLI 的 cancel 子命令通过 ROS 2 Action 标准 cancel service 请求取消当前任务。调度节点取消当前 Nav2 goal；若视觉停靠正在执行，则向 `/inspection/docking/cancel` 发布停止请求。视觉节点收到取消后立即发布零速度并结束停靠服务。任务结束后释放活动任务锁，回到 IDLE（若此前已禁用则回到 DISABLED）。

### 4.3 异常恢复策略

- Nav2 服务不可用、goal 被拒绝、导航失败或超时：进入 RECOVERING，最多重试 `recovery_attempts` 次；仍失败则记录该工位跳过。
- 黄色标记不可见、图像过期、前方障碍距离低于安全阈值或对准超时：停止底盘并进入 RECOVERING；重试仍失败则跳过该工位检查，不会在未对准时调用检查服务。
- 工位任务服务未就绪、响应超时或 LaserScan 数据无效/过期：进入 RECOVERING，按配置次数重试；仍失败则记录检查失败。
- 返程失败：记录返程异常，任务结果标记为失败。
- 缺少 AMCL 初始位姿：拒绝接收任务，避免无法执行返程。

每次状态变化均以 `[STATE]` 前缀写入调度节点日志。

## 五、15% 选做：工位精对准

### 5.1 场景与标记

`final_ws/worlds/turtlebot3_docking.world` 通过 include 复用 TurtleBot3 原始世界模型，并额外添加三个无碰撞的黄色 L 形工位标记：竖直黄色视觉板与同色地面方形标记相连，满足地面标记可见的场景要求，同时保留前向相机容易识别的竖直参照面。墙体和原场景模型不做修改。当前仿真配置将标记中心放在 Gazebo world 坐标：

- A：(-1.50, -0.85, 0.18)
- B：(-1.50, 0.15, 0.18)
- C：(-1.50, 1.15, 0.18)

竖直面尺寸为横向宽 0.42 m、厚 0.02 m、高 0.36 m；地面方形标记尺寸为 0.42 m × 0.42 m、厚 0.01 m，铺设在竖直面的底部。标记中心按对应预停靠位姿前方约 0.65 m 布置，机器人朝向 +Y。相机检测黄色连通区域，竖直面提供稳定的前向视觉参照，地面方形标记用于满足场景中的地面标记要求。以上是当前 CI 仿真配置，不代表已完成 map-to-world 实测校准；若课程地图坐标系与 Gazebo world 不重合，仍须先校准变换并同步调整位置。

### 5.2 视觉检测

视觉节点订阅 `/camera/image_raw`，使用 OpenCV 将 BGR 图像转换到 HSV 空间，通过黄色阈值分割、形态学开闭运算和轮廓筛选提取黄色视觉板。对面积占比最接近目标值的候选轮廓计算横向中心偏差和面积占比；偏航误差则由目标工位 yaw 与 AMCL map-frame yaw 的差计算。
- 归一化横向中心偏差；
- 轮廓面积占整幅图像面积的比例；
- 最小外接矩形相对图像水平线的角度。

采用 TurtleBot3 Waffle Pi RGB 相机模型。run `49700502762` 的相机话题平均约 18.2 Hz，采样窗口测得最大帧间隔约 0.344 s；A/B/C 均检测到黄色标记。相机发布正常不等于停靠控制已收敛。

### 5.3 P 控制与停止条件

控制器根据标记面积、图像横向中心和目标偏航误差计算低速线速度与角速度。停靠期间使用里程计相对偏航增量获得连续反馈，并对离散 AMCL map->odom 修正进行限速融合，避免定位跳变直接驱动角度控制轴切换。最新混合控制策略在单轴超差时单独修正该轴；两轴同时超差时采用耦合反馈，仅在合成角速度接近零时脱困；两轴角度误差均在容差内时不因面积误差继续旋转。

本轮通过版本为提交 `4677cec300d52bb02a2a89809f3f9a85827c713c`（短 SHA `4677cec`），在前述混合控制基础上对 AMCL 离散航向修正进行连续化与限速融合。Gazebo/Nav2 集成测试 run `49712481853` 已完成 A/B/C 三站停靠、三次重复停靠和扰动恢复。三个工位均满足视觉停靠停止条件；重复性数据见第八节。

当前视觉停靠阈值仍为 `lateral_tolerance=0.035`、`area_tolerance=0.015`、`angle_tolerance_deg=4.0`，连续稳定帧数 8。测试通过的是实际控制闭环与现有阈值，不是通过放宽验收阈值获得。

当横向偏差、面积偏差和角度偏差同时进入阈值，并连续满足 `stable_frames` 帧时，停靠成功；节点发布零速度并返回误差、迭代次数。若相机图像过期、黄色标记丢失、前方 LaserScan 距离过近或达到超时，则发布零速度并返回失败。每帧误差以 `[DOCK_ERROR]` 日志记录，成功以 `[DOCK] success` 记录。

### 5.4 重复性与挪偏恢复验证

使用 `scripts/evaluate_docking_repeatability.py` 在 B 工位进行三次独立导航与视觉停靠，记录每次停靠后的 AMCL 位姿；随后施加旋转和前进扰动，再导航回预停靠位姿并执行第四次停靠。实测结果：

| 指标 | 实测 | 项目验收阈值 | 结果 |
|---|---:|---:|---|
| 独立重复停靠次数 | 3 | 3 次 | 通过 |
| 最大位置离散度 | 0.0640 m | ≤ 0.150 m | 通过 |
| 最大航向离散度 | 4.095° | ≤ 10° | 通过 |
| 扰动后恢复位置误差 | 0.0476 m | ≤ 0.150 m | 通过 |
| 扰动后恢复航向误差 | 1.850° | ≤ 10° | 通过 |
| 停靠尝试 | 4 次均一次成功 | 无失败重试 | 通过 |

CSV：`docking_repeatability/docking_repeatability.csv`；指标：`docking_repeatability/docking_repeatability_metrics.txt`；过程日志：`docking_repeatability.log`。前后图像包括 `trial_01_before/after.png` 至 `trial_03_before/after.png`，以及 `perturbation_before.png`、`perturbation_at_predock.png`、`perturbation_after.png`。这些文件均包含在 run `49712481853` 的 Artifact 中。

项目阈值为自行设定的重复性验收标准，并非课程题目指定值；本轮实测结果满足该标准。
 
## 六、工位检查内容

工位任务节点独立运行，订阅 `/scan` 并提供标准服务 `/inspection/perform`。收到检查请求后：
1. 检查是否收到过 LaserScan；
2. 检查最近一帧数据是否在设定超时时间内（默认 2.0 秒）；
3. 统计处于 `range_min` 与 `range_max` 之间的有限有效采样数；
4. 有效采样不少于默认阈值 10 时检查通过，并返回有效采样数和最近障碍距离；否则返回失败原因。

调度节点只有在视觉停靠成功后才调用该服务，并将服务结果记录到 Action result。

## 七、构建、运行与验证

详细命令见 `final_ws/README.md`。运行顺序为：
1. 使用项目 world 文件启动 Gazebo；
2. 启动 Waffle Pi 的 robot_state_publisher 并生成机器人实体；
3. 确认 `/scan` 和 `/camera/image_raw` 均正常发布；
4. 使用课程地图启动 Nav2，在 RViz 设置初始位姿；
5. 启动巡检调度、视觉停靠和工位任务节点；
6. 提交至少三个真实可达的 map-frame 预停靠位姿；
7. 执行重复停靠和人为挪偏恢复试验；
8. 保存日志、截图和 Action feedback/result。

## 八、测试与结果记录

已有一轮完整集成验收在 GitHub Actions 的 Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic / Nav2 环境通过：run：[`49712481853`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/49712481853)，对应提交 `4677cec300d52bb02a2a89809f3f9a85827c713c`。该轮工作流结论为 `success`，ROS 2 包构建、三工位巡检、重复性测试、扰动恢复、取消与并发测试、证据归档步骤全部完成。需要区分：这是一次完整通过的 CI 仿真记录，不代表后续每次 CI 复测都稳定通过。

| 测试项目 | 实际结果 | 结论 |
|---|---|---|
| ROS 2 colcon 构建 | `inspection_interfaces` 与 `inspection_robot` 构建成功 | 通过 |
| 相机话题 | `/camera/image_raw` 平均约 15.59 Hz；采样窗口最大帧间隔约 0.429 s | 通过 |
| 黄色标记与视觉停靠 | A、B、C 均出现 `[DOCK] success`；均进入工位检查 | 通过 |
| 三工位巡检 | A/B/C 均完成 LaserScan 检查；有效采样分别为 323、329、329 | 通过 |
| 检查顺序 | 每站均先完成视觉停靠，再执行 LaserScan 检查 | 通过 |
| 返回起点 | 完成三站后进入 RETURNING，随后回到 IDLE | 通过 |
| 重复停靠 | B 工位独立停靠 3/3 成功；位置离散 0.0640 m，航向离散 4.095° | 通过 |
| 扰动恢复 | 扰动后位置误差 0.0476 m，航向误差 1.850° | 通过 |
| 外部取消 | 独立 CLI 发出取消；活动 Nav2 goal 停止；调度器回到 IDLE 且重新接单 | 通过 |
| 并发请求 | 第二个同时提交的任务被明确拒绝 | 通过 |
| 状态服务 | disable 后停止接单，enable 后恢复接单 | 通过 |
| 证据归档 | 日志、CSV、地图、参数、场景图和停靠图上传为 workflow artifact | 通过 |

### 8.1 状态序列与任务结果

主巡检客户端返回：

```text
Inspection task accepted: A, B, C
[NAVIGATING] 0/3 A
[DOCKING] 0/3 A
[INSPECTING] 0/3 A
[INSPECTING] 1/3 A: 323 valid LaserScan samples
[NAVIGATING] 1/3 B
[DOCKING] 1/3 B
[INSPECTING] 1/3 B
[INSPECTING] 2/3 B: 329 valid LaserScan samples
[NAVIGATING] 2/3 C
[DOCKING] 2/3 C
[INSPECTING] 2/3 C
[INSPECTING] 3/3 C: 329 valid LaserScan samples
[RETURNING] 3/3 START
Completed 3 station(s); 0 issue(s). All checks passed.
```

### 8.2 重复性和扰动恢复数据

```csv
trial,success,lateral_error,area_error,angle_error_deg,iterations,dock_attempts,failed_attempts
1,true,-0.018750,-0.014624,2.6048,117,1,0
2,true,-0.023438,-0.014243,0.0318,105,1,0
3,true,0.000000,-0.014769,2.6980,111,1,0
perturbed_recovery,true,-0.007813,-0.014206,0.9826,129,1,0
```

三次独立停靠均一次成功；施加模拟位移与旋转扰动后，第四次停靠也一次成功。精确位姿、CSV 和图像以 workflow artifact 中的原始文件为准。

### 8.3 取消与并发测试

取消测试日志显示 `goals_canceling=1`，独立客户端收到 `Inspection task canceled`；随后状态查询为 `success=True state=IDLE accepting_tasks=True`。并发测试的第二个任务返回 `Inspection task rejected`，没有启动第二条底盘控制流程。

### 8.4 截图与证据归档

最新证据包：[`final-project-inspection-gazebo-evidence`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/49712481853)。包含 Gazebo 场景截图、A/B/C 各站停靠前后截图、相机首帧、Nav2 初始化规划图、三站巡检日志、状态转移日志、停靠误差日志、重复性 CSV、扰动恢复图像、取消与并发日志、地图和 Nav2 参数。

Artifact ID：`16961276005`；文件名：`final-project-inspection-gazebo-evidence.zip`；文件大小约 9.7 MB。Artifact 保留期截至 2026-12-30，建议及时下载备份。

### 8.5 验收边界与复现说明

通过的 run `49712481853` 是 GitHub Actions 内的 Gazebo/Nav2 仿真，不等同于个人 Ubuntu 实机或真实 TurtleBot3 硬件测试。跨轮复测需单独说明：后续 run `49715051436` 使用与通过版本相同的 `docking.py` 文件内容（当前分支提交 `bc70c441` 也保留该文件内容），但主流程在 A 站完成检查后，前往 B 站的 Nav2 goal 超时；重复性脚本在首轮 staging 导航阶段以状态 6 中止，未形成新的重复性数据。该轮相机话题实测平均约 6.4 Hz、最大帧间隔约 0.551 s，而通过轮约 15.59 Hz、最大帧间隔约 0.429 s；Nav2 日志还出现 transform 时间戳丢弃和 controller progress 失败。现有证据支持“至少一轮完整通过”，但不足以宣称整个 Gazebo/Nav2 工作流跨轮稳定。地图质量仍建议在 RViz 中人工复核；报告不将仿真结果表述为真实硬件测试结果。

## 九、结论

本项目实现了由 ROS 2 Action 驱动的三工位自主巡检闭环，包含 Nav2 导航、黄色视觉标记精对准、独立 LaserScan 检查、任务 feedback/result、状态服务、取消、并发拒绝和返航。完整通过记录 run `49712481853`（提交 `4677cec`）显示：A/B/C 三站全部成功，0 issue 并返回起点；B 工位重复停靠 3/3 成功，模拟扰动恢复成功；外部取消和并发拒绝测试通过。当前分支 `bc70c441` 的停靠控制器文件与该通过版本相同，但后续复测 run `49715051436` 因 Nav2 导航超时未完整复现主流程，因此本文不把单次通过扩展为跨轮稳定性结论。

选做精对准数据满足项目设定的重复性标准：最大位置离散度 0.0640 m（阈值 0.150 m），最大航向离散度 4.095°（阈值 10°），扰动恢复位置误差 0.0476 m、航向误差 1.850°。所有四次停靠均一次成功。

因此，现有自动化仿真证据中包含一轮核心必做与选做精对准全部通过的完整记录；但后续 Nav2 复测未能完成，跨轮稳定性仍待确认。CI 仿真不替代个人 Ubuntu 环境或真实机器人硬件验收；地图质量建议在 RViz 中人工复核；提交前需核对姓名、学号与课程提交格式。
