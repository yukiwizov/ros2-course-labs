# 期末课程项目交付说明：可调用的自主巡检机器人

## 1. 项目定位与要求对应

本次期末项目的主交付对象是 `final_ws/src/` 中的自主巡检系统，不是此前 11 月 27 日的视觉 Follow-bot。旧实验保留在原目录中，作为课程前置实验与技术基础。

项目运行环境：Ubuntu 22.04、ROS 2 Humble、TurtleBot3 Waffle Pi、Gazebo Classic、Nav2、OpenCV/`cv_bridge`，以及课程前序实验生成的 `~/lab3_ws/map.yaml` 和 `map.pgm`。

核心闭环：命令行客户端提交至少三个工位的 Action goal；调度节点依次通过 Nav2 到达各工位预停靠位姿；视觉停靠节点识别前方竖直黄色视觉板并控制小车低速微调；只有视觉偏差稳定收敛后，调度节点才调用独立 LaserScan 工位检查服务；feedback 持续回报进度；任务结束后返回任务开始时的 AMCL 位姿并返回 result。

## 2. 本分支新增实现

### 2.1 接口包：`inspection_interfaces`

位置：`final_ws/src/inspection_interfaces/`

- `action/Inspection.action`：提交有序工位名称和 map-frame 预停靠位姿；返回任务汇总和逐站结果；反馈当前状态与进度。
- `srv/RobotStatus.srv`：支持 `query`、`enable`、`disable`，返回当前状态和接单能力。
- `srv/DockStation.srv`：请求视觉停靠指定工位，返回成功标志、横向误差、面积误差、目标朝向与 AMCL 朝向之间的偏航误差、迭代次数和说明。

### 2.2 机器人包：`inspection_robot`

位置：`final_ws/src/inspection_robot/`

- `scheduler.py`：唯一任务调度与 Action 服务端；通过 Nav2 ActionClient 导航；依次调用视觉停靠与工位检查；处理取消、并发拒绝和异常重试；记录状态转移。
- `docking.py`：订阅 Waffle Pi RGB 相机 `/camera/image_raw`，通过 HSV 黄色分割和轮廓筛选提取 L 形地面标记的可见黄色区域中心与面积；记录相机帧和候选检测数量用于诊断，采用横向/航向耦合的限速比例控制发布微调速度；目标偏航角以 AMCL map-frame 朝向为锚点，并使用 `/odom` 相对偏航增量连续反馈；检查前方 LaserScan 安全距离；在误差连续稳定后返回成功。
- `station_task.py`：独立工位检查节点，订阅 `/scan`，通过 `/inspection/perform` 服务检查 LaserScan 新鲜度和有效采样数。
- `cli.py`：统一命令行客户端，支持 `submit`、`status query/enable/disable)、`cancel`。
- `launch/inspection.launch.py`：同时启动调度节点、视觉停靠节点和独立工位任务节点。
- `final_ws/worlds/turtlebot3_docking.world`：复用原始 TurtleBot3 世界模型并增加三个无碰撞的黄色 L 形工位标记（竖直视觉面与地面方形标记相连），不修改原有墙体模型。

### 2.3 调度策略

- 控制权：Nav2 导航结束后，视觉停靠节点才接管 `/cmd_vel`；停靠服务返回成功并停止底盘后，才调用工位检查服务。
- 并发策略：拒绝第二个同时到达的巡检任务；不排队、不抢占，防止多个任务同时驱动底盘。
- 取消策略：客户端调用 ROS 2 Action 标准 cancel service；调度节点取消当前 Nav2 goal，并向视觉停靠节点发布停止请求；任务结束后释放活动任务锁并回到 IDLE。
- 导航异常：进入 RECOVERING，按参数 `recovery_attempts` 重试；重试仍失败则记录跳过该工位。
- 停靠异常：标记不可见、相机过期、前方障碍过近或微调超时均会发布零速度；按配置重试，耗尽后跳过该站检查。
- 检查异常：进入 RECOVERING，重试检查；仍失败则记录失败并继续。
- 返回策略：任务开始时保存 AMCL 初始位姿，所有工位处理后通过 Nav2 返回该位姿。
- 安全前提：没有收到 AMCL 初始位姿时拒绝任务；停靠速度受限并具有前方 LaserScan 安全阈值。

## 3. 状态机

| 状态 | 含义 | 主要转移条件 |
|---|---|---|
| IDLE | 空闲，等待新任务 | 接受有效 Action goal 后进入 NAVIGATING |
| NAVIGATING | Nav2 前往预停靠位姿 | 到达后进入 DOCKING；失败进入 RECOVERING |
| DOCKING | 相机识别黄色标记并进行微调 | 误差连续稳定进入阈值后进入 INSPECTING；异常进入 RECOVERING |
| INSPECTING | 调用独立工位检查服务 | 完成后前往下一工位；失败进入 RECOVERING |
| RECOVERING | 导航、对准或检查异常恢复 | 重试；耗尽后记录结果并继续后续工位 |
| RETURNING | 返回任务开始时的 AMCL 位姿 | 返回完成或失败后结束任务 |
| DISABLED | 通过状态服务禁用接单 | enable 后恢复 IDLE |

每次状态转移均使用 `[STATE]` 前缀写入调度节点日志。视觉节点使用 `[DOCK_ERROR]` 记录误差变化，并在稳定收敛后记录 `[DOCK] success`。

## 4. 构建与运行

完整命令见 [final_ws/README.md](../final_ws/README.md)。Nav2 `general_goal_checker` 的位置/朝向容差与 CI 统一为 0.05 m / 0.05 rad。

1. 使用项目 world 文件启动 Gazebo。
2. 启动 Waffle Pi 的 robot_state_publisher 并生成机器人实体。
3. 确认 `/scan` 和 `/camera/image_raw` 正常发布。
4. 使用课程地图启动 Nav2，在 RViz 中通过 2D Pose Estimate 设置初始位姿。
5. 启动 `inspection_robot` launch 文件。
6. 查询状态并提交至少三个真实可达的 map-frame 预停靠位姿。
7. 执行重复停靠与人为挪偏恢复测试。
8. 通过另一终端运行 `inspection_cli cancel` 验证取消路径。

世界文件中的黄色视觉板坐标是 Gazebo world 坐标，Action goal 使用 map 坐标。若两坐标系存在偏移或旋转，必须先校准变换；README 中的示例位置不能替代实际地图验证。

## 5. 自动化验证

- `.github/workflows/final-project-build.yml`：构建两个 ROS 2 包、检查 Python 语法、展示生成接口并运行 CLI 坐标解析 smoke test。
- `.github/workflows/final-project-nav2-integration.yml`：在 Gazebo + Nav2 中运行相机话题检查、三工位巡检、视觉停靠、返回起点、状态服务、并发拒绝和外部取消测试。
- `scripts/ci_gazebo_inspection.sh`：集成运行入口，输出日志、地图、截图和指标到 `/tmp/inspection_evidence/`。
- `scripts/smoke_test_inspection_cli.py`：验证工位参数格式、工位数量、坐标有限性和姿态四元数。

**最终验证结果（2026-12-18）：** 最终提交 `8523d400115e0ef51b98418216f9315f168dced2` 的三项自动化工作流均成功：
- [Gazebo/Nav2 三站集成验收 run `50338899640`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899640)
- [ROS 2 包构建 run `50338899719`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899719)
- [静态检查与归档 smoke test run `50338899814`](https://github.com/yukiwizov/ros2-course-labs/actions/runs/50338899814)

A/B/C 三站 LaserScan 有效样本分别为 326、327、333；任务结果为 `Completed 3 station(s); 0 issue(s). All checks passed.`，并成功返回起点。B 工位三次独立停靠全部成功，最大位置离散度 0.0608 m、最大航向离散度 2.439°；模拟扰动后恢复误差为 0.0143 m 和 0.287°。外部取消、并发拒绝、取消后恢复接单均通过。最终证据 Artifact ID `17245094346`，SHA-256 为 `61c70a3d650b98a926c0ffb8ae8553c568eaf7b45e2445dd67a56a7e5085ce8d`。

中间控制器版本曾出现视觉边界振荡；最终版本通过保持优先角度修正轴直至其自身误差回到容差内，避免控制轴在边界附近反复切换。本轮未放宽停靠阈值，三站集成、重复性、扰动恢复及取消/并发测试全部通过。CI 结果属于容器内 Gazebo/Nav2 仿真，不代表真实机器人硬件测试。地图结构校验通过，但视觉质量仍需在 RViz 中人工复核。

## 6. 15% 附加选做：工位精对准

本项目选择工位精对准，不实施强化学习 LaserScan 避障。选做验收材料应包括：

1. Gazebo 中三个黄色视觉板的场景截图；
2. 微调前后相机画面对比或连续视频；
3. `[DOCK_ERROR]` 偏差数值随时间收敛的日志；
4. 同一工位至少三次停靠后的 AMCL 位姿对比；
5. 人为挪偏后重新对准的过程与最终位姿；
6. 证明 DockStation 成功后才调用工位检查服务的日志。

重复性测试脚本为 `scripts/evaluate_docking_repeatability.py`；最终通过的 CI run `50338899640` 实测：B 工位三次停靠最大位置离散度 0.0608 m、最大航向离散度 2.439°；模拟扰动后恢复误差为 0.0143 m 与 0.287°。三次重复性试验和一次扰动恢复均成功；第 1 次重复试验首轮超时后重试成功，其余两次重复停靠及扰动恢复均首次成功。原始 CSV、指标文本、过程日志和前后图像保存在该 run 的 Artifact `17245094346` 中。

## 7. 提交包清单

最终压缩包按“学号+姓名”命名，至少包含：

1. `final_ws/src/` 整个源码目录（不含 build、install、log）。
2. `final_ws/worlds/turtlebot3_docking.world` 世界文件。
3. 中文实验报告：`reports/final-project-inspection-zh.md`。
4. 启动说明：`final_ws/README.md`。
5. 三工位巡检的 Gazebo/RViz 截图、Action feedback/result、状态序列日志。
6. 视觉对准误差曲线/日志、重复停靠位姿对比、挪偏恢复证据。
7. 取消、并发拒绝、异常恢复和返回起点的验证日志。
8. 启动 Nav2 精确预停靠配置的辅助脚本：`scripts/prepare_nav2_docking_params.py`。

姓名：ykkkk；学号：23333。提交前请核对并按学校要求替换为真实信息。现场实验日期、真实坐标、截图和结果必须按实际运行记录填写。
