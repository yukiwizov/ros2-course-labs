# 期末课程项目实验报告：可调用的自主巡检机器人

## 基本信息

- 姓名：ykkkk（提交前核对）
- 学号：23333（提交前核对）
- 实验日期：2026-12-18（GitHub Actions Gazebo/Nav2 自动化仿真验证日期）
- 最终验收版本：提交 `8523d400115e0ef51b98418216f9315f168dced2`（短 SHA `8523d40`）；集成仿真 run `50338899640`、ROS 2 构建 run `50338899719`、静态检查 run `50338899814` 均成功。在修复角度控制轴的容差边界切换问题后，最终集成仿真及构建、静态检查工作流全部通过。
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

最终提交 `8523d40` 保留 AMCL map->odom 修正的连续化与限速融合，并修正角度控制轴在容差边界附近反复切换的问题：一旦选择横向或航向作为优先修正轴，就保持该轴直到它自身回到容差范围，再选择仍超差的轴。最新控制器在集成仿真 run `50338899640` 中完成 A/B/C 三站精对准、检查、返航及重复停靠/扰动恢复验证。视觉停靠阈值仍为 `lateral_tolerance=0.035`、`area_tolerance=0.015`、`angle_tolerance_deg=4.0`，连续稳定帧数 8；本次修复没有放宽验收阈值。

当横向偏差、面积偏差和角度偏差同时进入阈值，并连续满足 `stable_frames` 帧时，停靠成功；节点发布零速度并返回误差、迭代次数。若相机图像过期、黄色标记丢失、前方 LaserScan 距离过近或达到超时，则发布零速度并返回失败。每帧误差以 `[DOCK_ERROR]` 日志记录，成功以 `[DOCK] success` 记录。

### 5.4 重复性与挪偏恢复验证

使用 `scripts/evaluate_docking_repeatability.py` 在 B 工位进行三次独立导航与视觉停靠，记录每次停靠后的 AMCL 位姿；随后施加模拟旋转和前进扰动，重新导航回预停靠位姿并执行恢复停靠。最终 run `50338899640` 的实测结果：

| 指标 | 实测 | 项目验收阈值 | 结果 |
|---|---:|---:|---|
| 独立重复停靠次数 | 3 | 3 次 | 通过 |
| 最大位置离散度 | 0.0608 m | ≤ 0.150 m | 通过 |
| 最大航向离散度 | 2.439° | ≤ 10° | 通过 |
| 扰动后恢复位置误差 | 0.0143 m | ≤ 0.150 m | 通过 |
| 扰动后恢复航向误差 | 0.287° | ≤ 10° | 通过 |
| 停靠尝试 | 3 次重复 + 1 次恢复均成功；第 1 次重复试验首轮超时后按策略重试成功 | 允许受控重试；最终全部成功 | 通过 |

CSV：`evidence/14-docking_repeatability.csv`；指标：`evidence/16-docking_repeatability_metrics.txt`；过程日志：`evidence/15-docking_repeatability.log`。每次停靠前后图像、扰动前后图像均包含在本轮 Artifact `17245094346` 中。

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

最终代码提交 `8523d400115e0ef51b98418216f9315f168dced2` 在 GitHub Actions 的 Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic / Nav2 环境完成验证。核心集成仿真：[run `50338899640`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899640)；ROS 2 工作区构建：[run `50338899719`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899719)；静态检查与提交包 smoke test：[run `50338899814`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899814)。三个工作流均以 `success` 结束。

| 测试项目 | 实际结果 | 结论 |
|---|---|---|
| ROS 2 colcon 构建 | `inspection_interfaces` 与 `inspection_robot` 构建成功；独立 ROS 2 build workflow 成功 | 通过 |
| Python/包元数据/脚本检查 | Python compile、package XML、shell syntax、打包 smoke test 均通过 | 通过 |
| 相机话题 | `/camera/image_raw` 采样平均约 17.68 Hz；采样记录的帧间隔约为 0.048–0.104 s | 通过 |
| 黄色标记与视觉停靠 | A、B、C 均出现 `[DOCK] success`，随后进入工位检查 | 通过 |
| 三工位巡检 | A/B/C 均完成 LaserScan 检查；有效采样分别为 326、327、333 | 通过 |
| 检查顺序 | 每站均先完成 Nav2 导航和视觉停靠，再执行 LaserScan 检查 | 通过 |
| 返回起点 | 三站完成后进入 RETURNING，回到 IDLE；主任务摘要为 0 issue | 通过 |
| 重复停靠 | B 工位三次独立停靠均成功；最大位置离散度 0.0608 m，最大航向离散度 2.439° | 通过 |
| 扰动恢复 | 模拟扰动后重新导航并完成停靠；位置误差 0.0143 m，航向误差 0.287° | 通过 |
| 外部取消 | 独立 CLI 请求取消，Nav2 活动 goal 被取消；调度器回到 IDLE 并重新接单 | 通过 |
| 并发请求 | 第二个同时提交的巡检任务被明确拒绝，没有启动第二条底盘控制流程 | 通过 |
| 状态服务 | disable/enable 状态切换与接单能力恢复测试通过 | 通过 |
| 证据归档 | Gazebo 场景、相机图、停靠图、重复性 CSV、状态/错误日志、地图与参数均上传 | 通过 |

### 8.1 状态序列与任务结果

主巡检日志 `evidence/22-inspection_success.log`：

```text
Inspection task accepted: A, B, C
[NAVIGATING] 0/3 A
[DOCKING] 0/3 A
[INSPECTING] 0/3 A
[INSPECTING] 1/3 A: 326 valid LaserScan samples; nearest obstacle 0.167 m
[NAVIGATING] 1/3 B
[DOCKING] 1/3 B
[INSPECTING] 1/3 B
[INSPECTING] 2/3 B: 327 valid LaserScan samples; nearest obstacle 0.341 m
[NAVIGATING] 2/3 C
[DOCKING] 2/3 C
[INSPECTING] 2/3 C
[INSPECTING] 3/3 C: 333 valid LaserScan samples; nearest obstacle 0.280 m
[RETURNING] 3/3 START
summary: Completed 3 station(s); 0 issue(s). All checks passed.
```

### 8.2 重复性和扰动恢复数据

最终 run 的原始 CSV：

```csv
trial,kind,success,x,y,yaw_rad,pose_source,odom_stamp_ns,odom_age_s,amcl_anchor_stamp_ns,amcl_anchor_age_s,anchor_match_delta_s,lateral_error,area_error,angle_error_deg,iterations,dock_attempts,failed_attempts,failure_messages
1,repeat,True,-1.539823,-0.767536,1.524267,amcl_map_to_odom_plus_live_odom,278923000000,0.0,246301000000,32.599,0.016,0.028125,0.002137,2.6659,27,2,1,"Docking timed out at B; last errors: lateral=0.2815, area=-0.0031, angle=5.62 deg."
2,repeat,True,-1.498205,-0.724680,1.549315,amcl_map_to_odom_plus_live_odom,327169000000,0.0,317603000000,9.497,0.012,-0.023438,-0.014373,0.5471,113,1,0,
3,repeat,True,-1.491839,-0.730165,1.566841,amcl_map_to_odom_plus_live_odom,392279000000,0.0,379689000000,12.511,0.010,0.016739,-0.014481,1.4209,120,1,0,
4,perturbed_recovery,True,-1.506569,-0.726861,1.551809,amcl_map_to_odom_plus_live_odom,432433000000,0.0,421355000000,11.045,0.006,-0.018750,-0.014224,1.1376,109,1,0,
```

三次重复性试验及一次扰动恢复均成功；其中第 1 次重复试验首轮停靠超时，按重试策略第二次成功（`dock_attempts=2`、`failed_attempts=1`），其余两次重复停靠和扰动恢复均首次成功。原始位姿和传感器时间戳信息以 `evidence/14-docking_repeatability.csv` 为准。项目设定的判据为最大位置离散度不超过 0.150 m、最大航向离散度不超过 10°；最终实测均满足判据。

### 8.3 取消与并发测试

取消客户端日志记录 `goals_canceling=1` 且 return code 为 0；调度器随后记录任务结束并回到 `IDLE accepting_tasks=True`。并发测试期间第二个任务被拒绝，随后第一个任务收到取消请求并正常释放调度器。相关文件：`evidence/10-cancel_request.log`、`evidence/11-concurrent_rejection.log`、`evidence/21-inspection_scheduler.log`。

### 8.4 截图与证据归档

最终证据包：[GitHub Actions Artifact `final-project-inspection-gazebo-evidence`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899640)。Artifact ID：`17245094346`，压缩文件约 10.8 MB，SHA-256：`61c70a3d650b98a926c0ffb8ae8553c568eaf7b45e2445dd67a56a7e5085ce8d`。包含 Gazebo 场景截图、A/B/C 停靠图、相机首帧、Nav2 初始化规划图、三站巡检日志、状态转移日志、停靠误差日志、重复性 CSV、扰动恢复图像、取消与并发日志、地图和 Nav2 参数。Artifact 可在 GitHub Actions 页面下载，保留至 2027-01-01（以 GitHub 页面显示为准）。

### 8.5 验收边界与复现说明

本轮是 Ubuntu 22.04 / ROS 2 Humble 容器中的 Gazebo Classic + Nav2 自动化仿真，不等同于个人电脑上的桌面 RViz 人工检查，也不等同于真实 TurtleBot3 硬件测试。地图 YAML/PGM 的分辨率、原点和图像结构通过自动校验，但校验日志明确提示地图视觉质量仍需在 RViz 中人工复核。当前尚未提供真实硬件运行记录或 rosbag；报告只把本轮结果表述为自动化仿真结果。

## 九、结论

本项目实现了由 ROS 2 Action 驱动的三工位自主巡检闭环，包含 Nav2 导航、黄色视觉标记精对准、独立 LaserScan 检查、任务 feedback/result、状态服务、外部取消、并发拒绝和返航。最终提交 `8523d40` 对应的 Gazebo/Nav2 集成仿真 run `50338899640`、ROS 2 构建 run `50338899719` 和静态检查 run `50338899814` 均成功。A/B/C 三站全部完成检查，主任务摘要为 0 issue 并返回起点。

选做精对准的 B 工位三次独立停靠全部成功，最大位置离散度为 0.0608 m、最大航向离散度为 2.439°；模拟扰动恢复位置误差为 0.0143 m、航向误差为 0.287°，均满足项目设定阈值。外部取消、并发拒绝、取消后恢复接单也通过自动化验证。

以上结论仅覆盖 GitHub Actions Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic / Nav2 仿真。地图结构自动预检通过，但 RViz 地图视觉质量仍建议人工复核；尚无真实机器人硬件测试和 rosbag 证据。提交前请核对姓名、学号以及学校要求的现场截图/报告格式。
