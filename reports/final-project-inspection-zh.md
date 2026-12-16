# 期末课程项目实验报告：可调用的自主巡检机器人

## 基本信息

- 姓名：ykkkk（提交前核对）
- 学号：23333（提交前核对）
- 实验日期：2026-12-16（GitHub Actions 仿真验证日期；提交前核对）
- 当前验收门槛：核心必做曾在 run `49700502762` 完整通过，但后续复测 `49702585609`、`49703700534`、`49704523964` 均至少有一个工位停靠失败，跨运行稳定性尚未达标；选做精对准未通过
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

控制器根据标记面积、图像横向中心和目标偏航误差计算低速线速度与角速度。标记面积误差用于前后靠近；停靠开始时以 AMCL 朝向建立 map-frame 基准，停靠期间使用 `/odom` 的相对偏航增量获得连续反馈。旧版耦合律 `kp_angle * heading_error - kp_lateral * lateral` 在两项抵消时出现零输出；提交 `6f138e55` 添加的脱困逻辑曾让 run `49700502762` 完成 A/B/C，但 run `49702585609` 与 `49703700534` 的 B 站重复性试验仍出现单轴/耦合模式切换形成的极限环。提交 `2b8af54e` 尝试带滞回的双轴优先控制，但 run `49704523964` 的 C 站实测在 `lateral_priority` 与 `heading_priority` 间反复切换，误差扩大到横向 0.07–0.145 m、航向约 10–12°。最新提交 `39fe8d6d` 改为混合控制：仅横向或航向单独超差时使用对应单轴反馈；两轴同时超差时使用耦合反馈，并仅在合成角速度接近零时启动脱困项；两轴均合格时不再因面积误差继续转向。该版本效果尚待 Gazebo/Nav2 实测。当前 Nav2 `general_goal_checker` 容差为 0.05 m / 0.05 rad；视觉停靠阈值为 `lateral_tolerance=0.035`、`area_tolerance=0.015`、`angle_tolerance_deg=4.0`，连续稳定帧数 8。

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

重复性测试使用 `scripts/evaluate_docking_repeatability.py`，要求在 B 工位完成三次独立导航/停靠并记录 AMCL 位姿，再施加旋转和前进扰动后重新对准。run `49702585609` 的 B 站首轮 lateral=0.1016、angle=6.10°，一次原地重试后仍为 lateral=0.0406、angle=3.03°；run `49703700534` 首轮 lateral=0.1047、angle=5.37°，重试后 lateral=0.0875、angle=4.79°；二者均未完成三轮位姿统计或扰动恢复。run `49704523964` 则在首轮停靠前遇到 Nav2 staging 目标接受超时。提交 `a6ab3212` 已让每次停靠按调度器 `recovery_attempts=1` 策略重试；提交 `39fe8d6d` 更新混合控制律，效果等待新一轮 CI。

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
| 偏差收敛 | lateral、area、angle 误差进入阈值并稳定 | **跨运行不稳定**（run `49700502762` 中 A/B/C 均成功；`49702585609` 中 B/C 失败；`49703700534` 中 A 失败；`49704523964` 中 B 失败） |
| 检查顺序 | DockStation 成功后才调用 /inspection/perform | **通过**（A/B/C 均在停靠成功后执行 LaserScan 检查） |
| 三工位巡检 | Nav2 到达三个预停靠位姿并完成视觉停靠 | **曾通过但未稳定复现**（run `49700502762` 返回 0 issue；后续 `49702585609` 有 2 issue，`49703700534` 与 `49704523964` 各有 1 issue） |
| 重复停靠 | 同一工位至少三次停靠位置基本一致 | **未通过**（run `49702585609` 两次停靠尝试后横向误差 0.0406 m；run `49703700534` 两次尝试后横向误差 0.0875 m；均未形成三轮位姿统计） |
| 挪偏恢复 | 人为挪偏后重新收敛到相同停靠位置 | **未完成**（重复停靠均未完成第一轮，扰动恢复阶段未执行；run `49704523964` 在 staging 导航阶段超时） |
| LaserScan 检查 | 每个已对准工位返回检查结果 | **不稳定**（run `49700502762` A/B/C 有效采样 319/328/329；run `49702585609` 仅 A 完成 325 个采样；run `49703700534` B/C 完成 331/333 个采样；run `49704523964` A/C 完成 321/324 个采样） |
| Feedback / Result | 客户端收到每站进度和最终汇总 | **已验证**（run `49700502762` 收到 3 个工位成功、0 issue；run `49702585609` 收到 A 成功、B/C 失败的 2 issue 汇总） |
| 返回起点 | 所有工位处理后回到开始时 AMCL 位姿 | **通过**（日志记录 `RETURNING -> IDLE`，状态服务显示 `state=IDLE accepting_tasks=True`） |
| 并发请求与取消 | 第二个任务被拒绝；取消时底盘停止并回到 IDLE | **通过**（第二个任务被拒绝；外部取消请求成功；取消后 `state=IDLE accepting_tasks=True`） |
| 异常恢复 | 导航、相机或检查异常被记录，后续工位继续执行 | **部分通过**（成功路径中 B/C 可在重试后完成；其他运行仍有工位重试失败；取消和并发路径独立通过） |

### 8.1 状态序列日志

以下为两次 CI run 的状态序列摘要：`49700502762`（提交 `6f138e55`，三站通过）与 `49702585609`（提交 `a6ab3212`，B/C 失败）

```text
IDLE -> DISABLED -> IDLE
IDLE -> NAVIGATING (A) -> DOCKING -> INSPECTING
INSPECTING -> NAVIGATING (B) -> DOCKING -> RECOVERING -> DOCKING (success) -> INSPECTING
INSPECTING -> NAVIGATING (C) -> DOCKING -> RECOVERING -> DOCKING (success) -> INSPECTING
INSPECTING -> RETURNING -> IDLE
IDLE -> NAVIGATING (CancelA) -> IDLE (external cancel)
```

### 8.2 运行截图与证据文件

CI 证据包：<https://github.com/yukiwizov/ros2-course-labs/actions/runs/49700502762>（曾完整通过），<https://github.com/yukiwizov/ros2-course-labs/actions/runs/49702585609>（Artifact `16957075481`），<https://github.com/yukiwizov/ros2-course-labs/actions/runs/49703700534>（Artifact `16956937935`），<https://github.com/yukiwizov/ros2-course-labs/actions/runs/49704523964>（Artifact `16957875302`）。

run `49700502762` 的证据包包含 Gazebo 场景截图 `gazebo_scene.png`、Nav2 初始化规划图、相机首帧和 A/B/C 停靠前后截图；run `49702585609` 另保留了 A 成功、B/C 超时以及重复性试验首轮图像。后者的控制日志记录了 B 站在 `lateral_escape` 与 `coupled` 之间频繁切换，横向误差停留在 0.039–0.053，未形成稳定收敛。

取消与并发证据见 `cancel_request.log`、`inspection_cancel_client.log`、`concurrent_rejection.log`、`status_after_cancel.txt` 和 `inspection_metrics.txt`。重复性脚本第一轮未完成，因此当前没有三轮位姿 CSV，也没有扰动恢复日志。

## 九、结论

项目代码将任务调度、Nav2 导航、视觉精对准、LaserScan 工位检查和命令行客户端分离。视觉停靠模块以黄色标记的图像误差为反馈，使用低速比例控制完成微调；调度节点通过停靠服务的成功响应约束工位检查的执行时机。

run `49700502762`（提交 `6f138e55`）曾完成三站巡检，B/C 各经一次原地重试后成功；但 run `49702585609`（提交 `a6ab3212`）复测时 A 成功而 B/C 失败，说明视觉停靠跨运行稳定性仍未达到验收要求。

run `49702585609` 的日志表明，原脱困逻辑仍会在横向单轴与耦合控制之间切换，导致 B 站横向误差在约 0.039–0.053 间振荡；一次原地重试后最终误差为 lateral=0.0406、angle=3.03°，高于横向阈值 0.035。提交 `2b8af54e` 已改为带滞回的超差轴优先控制：所选轴回到容差内才释放优先级，两个角度误差均合格时不再继续转向。该版本尚待 Gazebo/Nav2 实测确认。
