# 实验报告：ROS 2 工作空间、功能包、命名空间与通信图

**姓名：**（填写）  
**学号：**（填写）  
**实验日期：**（填写）  
**环境：** Ubuntu 22.04 / ROS 2 Humble（GitHub Actions 自动化验证环境）

## 一、实验目的

1. 掌握 ROS 2 工作空间与 Python 功能包的创建、构建和 source 流程。
2. 理解节点、话题、命名空间和完全限定名称（FQN）。
3. 实现机器人驱动、传感器、遥控和监控节点。
4. 通过单机器人、双机器人及跨命名空间 remapping 验证通信图。

## 二、功能包与节点设计

本实验按要求划分为三个功能包：

| 功能包 | 可执行节点 | 职责 |
|---|---|---|
| `robot_core` | `driver` | 订阅 `cmd_vel`（`geometry_msgs/msg/Twist`），显示收到的速度命令 |
| `robot_core` | `sensor` | 周期发布 `reading`（`std_msgs/msg/String`） |
| `robot_core` | `teleop` | 从终端读取 WASD 按键并发布 Twist |
| `robot_monitor` | `monitor` | 订阅 reading 并输出监测值 |
| `robot_bringup` | launch | 启动单机器人或双机器人节点组 |

相对话题名称在命名空间中解析。例如在 `/robot_1` 下，`reading` 和 `cmd_vel` 分别解析为 `/robot_1/reading`、`/robot_1/cmd_vel`。

## 三、构建与运行步骤

### 1. 构建工作空间

将 `robot_core`、`robot_monitor`、`robot_bringup` 放在 `~/ros2_ws/src/` 下：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
```

### 2. 单机器人测试

```bash
ros2 launch robot_bringup single_robot.launch.py namespace:=robot_1
ros2 node list
ros2 topic list
ros2 topic echo /robot_1/reading
```

### 3. 双机器人测试

```bash
ros2 launch robot_bringup two_robot.launch.py
ros2 node list
ros2 topic list
ros2 topic echo /robot_1/reading
ros2 topic echo /robot_2/reading
```

### 4. 键盘遥控与跨命名空间 remapping

```bash
ros2 run robot_core teleop --ros-args -r cmd_vel:=/robot_1/cmd_vel
```

另一个终端可控制第二个机器人：

```bash
ros2 run robot_core teleop --ros-args -r cmd_vel:=/robot_2/cmd_vel
```

跨命名空间测试：将 teleop 节点放在 `/robot_1` 命名空间，但把输出 remap 到 `/robot_2/cmd_vel`：

```bash
ros2 run robot_core teleop --ros-args -r __ns:=/robot_1 -r cmd_vel:=/robot_2/cmd_vel
```

按键：W/S 前进后退，A/D 左右转，空格停车，Q 退出。退出时节点发送零速度。

### 5. 同一地面站同时控制两台机器人（Part 4.2）

不修改 `robot_core/robot_core/teleop.py`。新增 `teleop_fanout` 节点，订阅地面站的单一 `/cmd_vel`，将收到的 `Twist` 原样转发到 `/robot_1/cmd_vel` 和 `/robot_2/cmd_vel`。运行方式：

```bash
# 终端 1：启动一对多速度指令分发
ros2 run robot_core teleop_fanout

# 终端 2：只启动一个键盘地面站
ros2 run robot_core teleop
```

因此同一次按键只由一个地面站产生一条速度指令，再由分发节点送往两个机器人。该方案与启动两个独立键盘进程不同，不需要同时操作两个终端，也没有修改原 teleop 源码。分发节点仅负责 ROS 话题转发；当前 driver 是日志接收端，不代表 Gazebo 底盘实际运动。

### 命名空间与重映射分析（对应 Part 3）

本实现把 `driver`、`sensor`、`monitor` 中的话题名写成相对名称 `cmd_vel`、`reading`。在 launch 文件中给节点设置 `namespace='robot_1'` 或 `namespace='robot_2'` 后，ROS 2 自动把相对名称解析为对应命名空间下的完全限定名称，因此不必为两台机器人复制或修改节点源码。

- `__ns` 改变节点命名空间，因而影响相对话题名的解析结果。
- `__node` 只改变节点名称，不会自动改变话题名称；当命名空间已使节点 FQN 唯一时，额外改节点名通常不是必须的。
- remapping 改变指定话题名称的最终目标。它适合在不改 `teleop` 源码的情况下，将默认 `cmd_vel` 接到指定机器人的命令话题。
- 绝对话题名以 `/` 开头，不会再自动添加节点命名空间；如果 remap 规则的源名称与实际解析后的名称不匹配，重映射就不会按预期生效。

### 地面站控制范围（对应 Part 4）

Part 4.1 使用 `cmd_vel:=/robot_1/cmd_vel`，单一 teleop 只向 robot 1 发布命令；robot 2 的 driver 不应收到该命令。Part 4.2 不修改 `teleop` 源码，增加 `teleop_fanout` 节点，将同一条 `/cmd_vel` Twist 消息复制到两个机器人命令话题。CI 分别验证单机器人隔离、跨命名空间重映射，以及一条输入同时到达两个输出；这些测试验证的是 ROS 话题通信，不是 Gazebo 底盘运动。

## 四、通信图检查

使用以下命令记录节点、话题、类型及连接关系：

```bash
ros2 node list
ros2 topic list
ros2 topic info /robot_1/cmd_vel --verbose
ros2 topic info /robot_2/cmd_vel --verbose
ros2 topic info /robot_1/reading --verbose
ros2 node info /robot_1/monitor
rqt_graph
```

## 五、结果记录

| 测试项 | 实际结果 |
|---|---|
| 工作空间与三个功能包构建成功 | GitHub Actions ROS 2 Humble 全量构建：通过 |
| 双机器人 ROS graph 与 String 消息 | GitHub Actions：通过；双 namespace、节点、reading 话题均发现 |
| PTY 键盘输入、Part 4.1 单独控制 robot 1、跨 namespace remap | GitHub Actions：通过；实际 Twist 只到达目标机器人 |
| 单一 Twist 输入同时转发至两个机器人 | GitHub Actions：通过；W/A/D/空格四种输入均到达两个输出话题 |
| 单机器人节点和话题 | 单/双机器人 launch 文件已提供；双机器人 graph 已由 CI 检查 |
| 双机器人命名空间隔离 | `/robot_1`、`/robot_2` 各自拥有 driver、sensor、monitor 端点 |
| String reading 被 monitor 接收 | 两个 reading 话题均收到 String 消息 |
| teleop 正确发布 Twist | PTY 键盘集成测试通过 |
| 跨命名空间 remapping 生效 | `/robot_1` 命名空间的 teleop remap 到 `/robot_2/cmd_vel`，消息路由测试通过 |

**自动化运行证据：** [Dual-robot ROS graph workflow](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46863596299)，包含实时 DDS publisher/subscriber endpoint 生成的节点—话题图、节点列表、话题类型和 PTY 遥控截图。  

**截图 1：** 单机器人节点/话题图（真实截图）  
**截图 2：** 双机器人 rqt_graph（真实截图）  
**截图 3：** 两个 reading 话题及消息内容（真实截图）  
**截图 4：** 跨命名空间 remapping 的 topic info（真实截图）

## 六、问题与分析

本实验的关键问题是相对名称与绝对名称的解析差异。节点处于 `/robot_1` 命名空间时，相对话题 `cmd_vel` 会解析为 `/robot_1/cmd_vel`；绝对名称 `/robot_2/cmd_vel` 不会再附加 `/robot_1`。因此跨 namespace remapping 必须匹配 ROS 解析后的实际话题名。多机器人遥控采用 fanout 节点把同一 Twist 转发到两个命令话题，避免操作两个独立键盘终端。

## 七、实验总结

双机器人 launch 与实时 DDS graph 验证了节点命名空间隔离、String 传感器话题及 monitor 订阅；PTY 遥控验证了单机器人隔离、跨命名空间 remap 和一对多 fanout。这里的 driver 用于验证通信端点和命令数据，不代表 Gazebo 底盘已实际运动。

> 本仓库的 driver 是通信图实验中的命令接收端，会记录 Twist 命令；它不是 Gazebo 底盘驱动，不应将日志接收误写成真实机器人运动测试。
