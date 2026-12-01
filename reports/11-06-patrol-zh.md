# 实验报告：巡逻机器人 Service 与 Action

**姓名：**（填写）  
**学号：**（填写）  
**实验日期：**（填写）  
**环境：** Ubuntu 22.04 / ROS 2 Humble（以实际环境为准）

## 一、实验目的

1. 使用自定义接口定义 ROS 2 Service 和 Action。
2. 实现机器人自动巡逻与键盘控制模式切换。
3. 理解 Action 的目标、反馈、结果，以及任务取消机制。

## 二、接口设计

接口包：`labs/11-06-patrol/patrol_interfaces/`

- `Patrol.action`：Goal 为 waypoint 列表（`geometry_msgs/Point[]`）；Feedback 用于报告已到达的 waypoint；Result 报告任务是否成功。
- `SwitchMode.srv`：Request 为 `bool keyboard_control`；Response 为描述切换结果的 `string message`。

请以仓库接口定义文件为准核对字段名称和顺序。

## 三、节点设计

机器人节点位于 `labs/11-06-patrol/patrol_robot/`，主要职责包括：
- 订阅里程计以估计机器人位姿；
- 通过 Action Server 接收巡逻 waypoint 并输出二维平面速度指令；另有 `patrol_goal_client` 负责提交目标并打印 feedback/result；
- 通过 Service 切换自动巡逻与键盘控制模式，并由 `mode_switch_client` 作为服务客户端发送切换请求；
- 通过 `patrol_keyboard_teleop` 终端节点发布 `/teleop/cmd_vel`，支持 WASD、空格停车和 Q 退出；
- 将机器人建模为二维平面上的点，自动模式按固定速度沿当前位置到目标点的方向移动，不使用角速度；手动模式用 X/Y 方向速度表示上下左右；
- 手动模式暂停当前 Action 的 waypoint 进度，切回自动模式后从当前里程计位置继续；
- 每秒输出二维坐标、当前模式和累计里程；
- 在里程计或遥控输入超时等异常情况下采取停车保护；
- 拒绝重复提交的巡逻目标。

## 四、实验步骤

1. 构建接口包和机器人包，并 source 工作空间。
2. 启动仿真机器人及巡逻节点。
3. 检查 Action 与 Service 是否可见：`ros2 action list`、`ros2 service list`。
4. 使用 `mode_switch_client` 调用模式切换 Service；键盘模式下运行 `ros2 run patrol_robot patrol_keyboard_teleop`，测试 W/S 的 X 轴移动、A/D 的 Y 轴移动和超时停车。
5. 使用 `patrol_goal_client` 提交多个巡逻点，观察 Action feedback/result。
6. 在巡逻过程中切换手动模式，确认 waypoint 进度暂停；切回自动模式，确认从当前里程计位置继续。
7. 在任务执行中测试取消目标、重复目标提交及模式切换。
8. 测试里程计中断或遥控输入停止时是否安全停车。

## 五、结果记录

| 测试项 | 实际结果 |
|---|---|
| 自定义接口成功构建 | GitHub CI：通过 |
| 模式切换 Service 与单 waypoint Action（合成里程计） | GitHub CI：通过 |
| W/S/A/D 平面键位映射及 PTY W 输入/超时停车 | GitHub Actions：通过（键位逻辑与终端输入测试） |
| Action / Service 专用客户端 | GitHub Actions：通过；Action feedback/result 与 Service response 均已验证 |
| 二维恒速向量、零角速度、里程计累计距离 | GitHub Actions：通过 |
| Action 手动暂停与自动恢复 | GitHub Actions：通过（合成里程计集成测试） |
| Gazebo 实际巡逻、交互键盘运动与取消停车 | （仍需在课程环境测试） |
| Service 模式切换 | GitHub Actions：专用客户端及服务响应测试通过 |
| 键盘 teleop 输入与超时停车 | GitHub Actions：PTY W 输入及按键超时停车通过；A/D 由键位逻辑测试覆盖 |
| Action waypoint 执行与反馈 | GitHub Actions：合成里程计下 Action Goal、point_arrived feedback 与 result 通过 |
| Action 取消后停车 | （填写） |
| 重复 Goal 被正确处理 | （填写） |
| 输入/里程计超时保护 | 键盘输入超时 CI 测试通过；真实里程计中断停车仍需课程环境实测 |

**截图 1：** Service 调用及响应（插入真实截图）  
**截图 2：** Action Goal、Feedback 与 Result（插入真实截图）  
**截图 3：** Gazebo 巡逻过程（插入真实截图）

## 六、问题与分析

（记录坐标系、里程计误差、速度控制、Action 并发或取消行为方面的问题。）

## 七、实验总结

（结合实际测试讨论 Service 与 Action 的适用场景，以及异常情况下的安全处理。）
