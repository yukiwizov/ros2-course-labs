# 期末课程项目实验报告：可调用的自主巡检机器人

## 基本信息

- 姓名：ykkkk（提交前核对）
- 学号：23333（提交前核对）
- 实验日期：2026-12-10（GitHub Actions 仿真验证日期；提交前核对）
- 当前验收门槛：核心必做已通过（CI run `49700502762`）；选做精对准仍未通过（重复停靠三轮和挪偏恢复尚无完整证据）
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

采用 TurtleBot3 Waffle Pi RGB 相机模型。CI run `49700502762` 的相机话题平均约 18.2 Hz，采样窗口测得最大帧间隔约 0.344 s；A/B/C 均检测到黄色标记。图像话题存在不等于停靠控制已收敛。

### 5.3 P 控制与停止条件

控制器根据标记面积、图像横向中心和目标偏航误差计算低速线速度与角速度，并对速度设置上限。标记面积误差用于前后靠近；停靠开始时以 AMCL 朝向建立 map-frame 基准，停靠期间通过 `/odom` 的相对偏航增量获得连续角度反馈。原耦合律为 `kp_angle * heading_error - kp_lateral * lateral`，当前参数 `kp_angle=0.60`、`kp_lateral=0.45`、`kp_area=0.32`。CI run `49607408983` 暴露了耦合项相互抵消后 `cmd_w≈0` 的非目标平衡点：B 站重复性试验横向误差约 0.0594、航向误差约 2.55°，机器人多个周期保持不动。提交 `6f138e55` 增加了仅在角速度合成值绝对值小于 0.01 rad/s、且仍未满足阈值时触发的脱困分支，按横向/航向误差相对各自容差的超差比例选择反馈项；该改动的效果须以提交 `6f138e55` 对应的 Gazebo/Nav2 CI 结果确认，不能仅凭代码变更认定收敛。CI 实际使用的 Nav2 `general_goal_checker` 容差为 0.05 m / 0.05 rad；本地 README 已统一为同一组数值。默认停靠阈值包括 `lateral_tolerance=0.035`、`area_tolerance=0.015`、`angle_tolerance_deg=4.0` 和连续稳定帧数 8。

当横向偏差、面积偏差和角度偏差同时进入阈值，并连续满足 `stable_frames` 帧时，停靠成功；节点发布零速度并返回误差、迭代次数。若相机图像过期、黄色标记丢失、前方 LaserScan 距离过近或达到超时，则发布零速度并返回失败。每帧误差以 `[DOCK_ERROR]` 日志记录，成功以 `[DOCK] success` 记录。

### 5.4 重复性与挪偏恢复验证方案

仓库提供 `scripts/evaluate_docking_repeatability.py`。该脚本通过 Nav2 将机器人三次导航到同一预停靠位姿，每次调用 `/inspection/dock`，记录 AMCL 最终位姿，并保存停靠前后相机图像。随后脚本通过低速 `/cmd_vel` 旋转和短距离前进制造可重复的模拟偏移，再次导航回同一预停靠位姿并执行视觉停靠。

默认验收阈值为重复停靠位置最大两两距离不超过 0.15 m、偏航角差不超过 10°；扰动恢复结果与前三次停靠均值比较。该阈值是项目自行设定的验证标准，并非题目指定值。脚本产生 CSV、指标文本和相机图像；如需补充人工操作证据，可用 TurtleBot3 teleop 人工挪动后再次运行脚本。

选择同一工位至少重复停靠三次，记录停靠结束后的 AMCL 位姿；计算各次位置的最大两两距离和偏航角差。然后人为或通过模拟速度扰动将机器人挪偏并改变朝向，再次导航回同一工位，记录误差收敛过程和最终位姿。报告中应附上：
1. 黄色标记在 Gazebo 场景中的截图；
2. 微调前后图像对比或连续视频；
3. `[DOCK_ERROR]` 误差序列；
4. 至少三次重复停靠的 AMCL 位姿对比；
5. 人为挪偏后重新对准的日志和截图；
6. 检查服务调用发生在停靠成功之后的日志证据。

重复性与挪偏恢复测试已独立于三站主流程执行。CI run `49607408983` 的 B 站重复性脚本在第一轮停靠即超时，最后误差为 lateral=0.0594、area=-0.0002、angle=2.55°；因此没有得到三次重复位姿统计，扰动恢复阶段也未执行。提交 `6f138e55` 针对日志定位到的零角速度抵消点增加脱困分支，效果等待该提交的新一轮 Gazebo/Nav2 实测。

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

> 下表结果必须在 GitHub Actions 和/或课程 Ubuntu 22.04 环境实际运行后填写。当前报告不预填虚构的成功数据。

| 测试项目 | 预期结果 | 实际结果 |
|---|---|---|
| ROS 2 colcon 构建 | 两个功能包构建成功 | **通过**（提交 `6f138e55` 的 run `49700502762`，`inspection_interfaces` 与 `inspection_robot` 均构建成功） |
| 接口生成 | Inspection Action、RobotStatus、DockStation 构建生成 | **通过**（同一 ROS 2 Humble build） |
| 相机话题 | `/camera/image_raw` 持续发布 sensor_msgs/Image | **通过**（平均约 18.2 Hz，测得最大帧间隔约 0.344 s） |
| 黄色标记检测 | 相机画面中识别到黄色矩形标记 | **通过**（A/B/C 三站均检测到） |
| 偏差收敛 | lateral、area、angle 误差进入阈值并稳定 | **通过（含恢复重试）**（A 首次停靠成功；B、C 首次超时后各经一次原地重试成功） |
| 检查顺序 | DockStation 成功后才调用 /inspection/perform | **通过**（A/B/C 均在停靠成功后执行 LaserScan 检查） |
| 三工位巡检 | Nav2 到达三个预停靠位姿并完成视觉停靠 | **通过**（run `49700502762` Action result：`Completed 3 station(s); 0 issue(s). All checks passed.`） |
| 重复停靠 | 同一工位至少三次停靠位置基本一致 | **未通过**（run `49700502762` 独立 B 站测试第一轮停靠超时，最后 lateral=0.0894、angle=4.76°，未形成三轮位姿统计；提交 `a6ab3212` 已让测试脚本按调度器策略增加一次原地重试，等待新运行验证） |
| 挪偏恢复 | 人为挪偏后重新收敛到相同停靠位置 | **未完成**（第一轮重复停靠失败导致后续试验未执行；新脚本会在每次停靠中先按调度器策略重试一次，但扰动恢复仍须取得实际通过证据） |
| LaserScan 检查 | 每个已对准工位返回检查结果 | **通过**（A：319 个有效采样、最近障碍 0.168 m；B：328 个有效采样、0.284 m；C：329 个有效采样、0.294 m） |
| Feedback / Result | 客户端收到每站进度和最终汇总 | **通过**（客户端收到 A/B/C 状态反馈，最终结果为 3 个工位成功、0 个 issue） |
| 返回起点 | 所有工位处理后回到开始时 AMCL 位姿 | **通过**（日志记录 `RETURNING -> IDLE`，状态服务显示 `state=IDLE accepting_tasks=True`） |
| 并发请求与取消 | 第二个任务被拒绝；取消时底盘停止并回到 IDLE | **通过**（第二个任务被拒绝；外部取消请求成功；取消后 `state=IDLE accepting_tasks=True`） |
| 异常恢复 | 导航、相机或检查异常被记录，后续工位继续执行 | **通过（已测试路径）**（B、C 首次停靠失败后均经一次重试成功并继续巡检；并发和取消路径独立通过） |

### 8.1 状态序列日志

以下为 CI run `49700502762`（提交 `6f138e55`）

```text
IDLE -> DISABLED -> IDLE
IDLE -> NAVIGATING (A) -> DOCKING -> INSPECTING
INSPECTING -> NAVIGATING (B) -> DOCKING -> RECOVERING -> DOCKING (success) -> INSPECTING
INSPECTING -> NAVIGATING (C) -> DOCKING -> RECOVERING -> DOCKING (success) -> INSPECTING
INSPECTING -> RETURNING -> IDLE
IDLE -> NAVIGATING (CancelA) -> IDLE (external cancel)
```

### 8.2 运行截图与证据文件

CI 证据包：<https://github.com/yukiwizov/ros2-course-labs/actions/runs/49700502762>（页面的 Artifacts 区可下载 `final-project-inspection-gazebo-evidence`，Artifact ID `16955641095`）。

该证据包包含 Gazebo 场景截图 `gazebo_scene.png`、Nav2 初始化规划图 `nav2_initialization_plan.png`、相机首帧及 A/B/C 停靠前后截图。A/B/C 均有成功画面，保留了首次超时画面；重复性证据只有 B 站第一轮的 `trial_01_before.png`，没有三轮位姿 CSV 或挪偏恢复截图。证据包还包含地图、相机话题信息、Nav2 参数 YAML、调度日志和客户端结果。

取消与并发证据见 `cancel_request.log`、`inspection_cancel_client.log`、`concurrent_rejection.log`、`status_after_cancel.txt` 和 `inspection_metrics.txt`。重复性脚本第一轮未完成，因此当前没有三轮位姿 CSV，也没有扰动恢复日志。

## 九、结论

项目代码将任务调度、Nav2 导航、视觉精对准、LaserScan 工位检查和命令行客户端分离。视觉停靠模块以黄色标记的图像误差为反馈，使用低速比例控制完成微调；调度节点通过停靠服务的成功响应约束工位检查的执行时机。

CI run `49700502762`（提交 `6f138e55`）中，ROS 2 Humble 构建通过；三站巡检、检查服务调用顺序、返航、外部取消、并发拒绝和调度器恢复均通过。选做精对准的重复性与挪偏恢复尚未通过，不能将本项目整体标记为最终验收完成。

日志表明原控制器的耦合角速度在横向/航向误差相互抵消时会陷入零输出；提交 `6f138e55` 增加了脱困分支。run `49700502762` 中 A/B/C 三站主流程均通过（B、C 各在一次恢复重试后成功），但重复性脚本没有使用调度器的重试流程，因第一次超时而提前终止。提交 `a6ab3212` 已调整重复性脚本：每次测试与扰动恢复均采用和 `scheduler.py` 一致的最多一次原地重试，并在 CSV 中保留失败尝试数和错误信息。该脚本修改仍需新 CI 实测，且三次重复停靠及扰动恢复证据尚未取得。
