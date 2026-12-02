# 实验报告：键盘遥控、Wanderbot 自动避障与离线建图

**姓名：**（填写）  
**学号：**（填写）  
**实验日期：** 2026-12-02（自动化仿真记录）  
**环境：** Ubuntu 22.04 / ROS 2 Humble / TurtleBot3 Waffle / Gazebo Classic 11.10.2

## 一、实验目的

1. 通过键盘事件和 ROS 话题实现 TurtleBot3 遥控。
2. 使用 LaserScan 前方测距与双状态状态机实现 Wanderbot 避障。
3. 使用 rosbag 记录传感器与坐标变换数据，通过 SLAM Toolbox 离线构建二维栅格地图。
4. 理解地图 YAML 参数及栅格图像素的含义。

## 二、程序设计

### 1. 键盘遥控

`key_publisher` 使用终端非规范模式逐字符读取按键，并将字符发布到 `keys`（`std_msgs/msg/String`）。`keys_to_twist` 将按键转换为目标线速度和角速度，再由 `ramped_vel(v_prev, v_target, dt, accel)` 限制每个周期速度变化量不超过 (a\Delta t)，以 10 Hz 发布 `geometry_msgs/msg/Twist`。

| 按键 | angular.z 系数 | linear.x 系数 | 作用 |
|---|---:|---:|---|
| w | 0 | 1 | 前进 |
| x | 0 | -1 | 后退 |
| a | 1 | 0 | 左转 |
| d | -1 | 0 | 右转 |
| s | 0 | 0 | 停止 |

### 2. Wanderbot

节点订阅 `/scan`，根据 LaserScan 的 `angle_min + i\cdot angle_increment` 计算每条射线的方向，只选择正前方 ±15° 的有效测距，过滤 NaN、无穷值以及超出 `range_min/range_max` 的读数，并取最小距离作为 `range_ahead`。

状态机有两个状态：

- 前进：发布正线速度；当前方距离小于安全阈值，或前进时间达到上限时，切换到旋转状态。
- 旋转：发布正角速度；旋转时间达到设定值后，切换回前进状态。

每次状态切换均重置计时起点。

### 3. 离线建图数据流

录制输入为 `/scan`、`/tf`、`/tf_static`、`/odom`。其中 LaserScan 提供环境测距，TF 提供传感器与机器人坐标系关系，里程计提供运动估计。SLAM Toolbox 回放处理 bag 并发布 `/map`，最终由 `map_saver_cli` 保存 PGM 栅格图及 YAML 元数据。

## 三、实验步骤与命令

### 1. 构建并运行键盘遥控

```bash
source /opt/ros/humble/setup.bash
cd ~/lab3_ws
colcon build --symlink-install --packages-select robot_lab
source install/setup.bash
ros2 run robot_lab key_publisher
# 新终端
ros2 run robot_lab keys_to_twist
```

按 w/x/a/d/s 操作，使用 `ros2 topic echo /cmd_vel` 检查速度输出。

### 2. 运行 Wanderbot

停止遥控节点后执行：

```bash
ros2 run robot_lab wander
ros2 topic echo /cmd_vel
```

可使用 `ros2 param set /wander safe_distance 0.5` 调整避障阈值。

### 3. 录制 rosbag

```bash
ROS2_COURSE_LABS=~/ros2-course-labs  # 改成仓库实际克隆路径
ros2 bag record --use-sim-time --qos-profile-overrides-path "$ROS2_COURSE_LABS/labs/11-13-teleop-wander/rosbag_qos.yaml" -o scan_demo /scan /tf /tf_static /odom
ros2 bag info scan_demo
python3 "$ROS2_COURSE_LABS/scripts/validate_rosbag.py" scan_demo
```

慢速驾驶并覆盖场地，重复经过同一区域以形成回环。录包使用 `--use-sim-time`，确保 rosbag 时间戳来自 Gazebo `/clock`，与回放时 `--clock` 同步；QoS 覆盖使 `/tf_static` 使用 transient-local，减少静态 TF 在录包开始前已发布而未被记录的风险。

### 4. 离线建图并保存

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
rviz2 --ros-args -p use_sim_time:=true
ros2 bag play --clock=20 scan_demo
# 回放结束后保持 SLAM Toolbox 运行
ros2 run nav2_map_server map_saver_cli -f ~/lab3_ws/map
python3 "$ROS2_COURSE_LABS/scripts/validate_nav_map.py" ~/lab3_ws/map.yaml
```

RViz Fixed Frame 设为 map，添加 Map 和 LaserScan 显示。

## 四、结果记录

| 检查项 | 实际结果 |
|---|---|
| 键位映射与速度加速度限幅 | GitHub CI：通过（无头单元测试） |
| LaserScan 前向扇区过滤、无效值处理 | GitHub CI：通过（合成 LaserScan） |
| Wanderbot 前进/旋转状态切换 | GitHub CI：通过（合成 LaserScan 与计时） |
| 无 LaserScan、扫描超时或前方无有效测距时的零速度保护 | GitHub Actions：通过（无效/未知扫描与超时合成测试） |
| rosbag metadata 话题/类型/消息数/数据文件预检 | GitHub Actions：通过（合成 metadata 正反例） |
| PGM 文件头、尺寸与像素数据长度预检 | GitHub Actions：通过（P2/P5、16-bit 与截断文件测试） |
| `/tf_static` transient-local 录包 QoS 配置 | GitHub Actions：配置结构检查通过 |
| Gazebo 中键盘驾驶（课程 key_publisher + keys_to_twist） | GitHub Actions：真实 PTY 键盘节点连接 Gazebo `/cmd_vel`；W/A/D/X/S 均验证方向或停车，44 条 Twist 消息 |
| Gazebo 中 Wanderbot 节点实际避障 | GitHub Actions：订阅真实 Gazebo `/scan`（73 条扫描），发布 115 条前进与 20 条旋转命令（共 135 条 Twist） |
| Gazebo 中真实模拟传感器 rosbag 录制 | Gazebo Classic：6,984 条消息，时长 72.9 s；/scan 364、/odom 2,146、/tf 3,560、/tf_static 1、/cmd_vel 913；bag metadata 预检通过 |
| SLAM Toolbox bag 回放建图 | Gazebo bag 回放成功生成 `/map`；Nav2 map_saver_cli 保存地图，RViz Map + LaserScan 显示正常 |
| map.pgm / map.yaml 保存及 PGM 结构预检 | 已保存并通过 validate_nav_map.py：88×102 px，0.05 m/cell，origin=(-2.94,-2.56,0)；PGM P5 / 255 |

**已取得的真实仿真证据：** `rviz_map.png`（RViz Map + LaserScan 截图）、`map.pgm`、`map.yaml`、`scan_demo/`（SQLite rosbag，约 4.2 MiB）及 `rosbag_info.txt`，均已随 GitHub Actions 仿真产物保存。地图为局部覆盖结果（88×102 px，约 4.4 m × 5.1 m），不是完整房间地图。

**行为与建图证据：** 自动化流程分别运行课程 `key_publisher` + `keys_to_twist`（PTY 按键）和真实 `wander` 节点（Gazebo LaserScan），再使用独立方形轨迹驱动完成建图 rosbag。前两项的 `/cmd_vel` 证据与建图 bag 分开记录；建图轨迹本身不冒充键盘或 Wanderbot 驱动。完整截图、地图、rosbag 和日志见 [Gazebo mapping workflow](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46872387410)。

## 五、思考题

### 1. occupied_thresh / free_thresh 判断什么？黑、白、灰分别表示什么？

YAML 中的 `occupied_thresh` 和 `free_thresh` 是将图像像素值转换为占据概率时使用的阈值：超过占据阈值的栅格判为占据，低于空闲阈值的栅格判为空闲，两者之间属于未知区域。常见地图配色中，黑色表示占据，白色表示空闲，灰色表示未知；具体像素到占据概率的映射还受 `negate` 参数影响，应结合实际 YAML 一起解释。

### 2. 为什么慢速、覆盖全场并重复经过同一地点？只原地转圈会怎样？

慢速有助于降低运动畸变和里程计误差对扫描匹配的影响；覆盖全场能提供足够的空间观测；重复经过同一地点能形成回环约束，帮助校正累计漂移。若只在原地旋转，传感器主要观测机器人周围同一位置的角向环境，缺少平移视差，难以得到完整、可靠的场地占据栅格地图。

### 3. 用录好的 bag 离线建图有什么好处？

录包将传感器数据、TF 和里程计固定下来，便于反复回放、调整 SLAM 参数并比较结果；调试时不必每次重新驾驶采集，也更容易复现实验。离线回放仍需正确处理仿真时间（`/clock`）和 TF 时间戳。

## 六、实验总结

本次 Gazebo Classic 自动化运行成功完成 TurtleBot3 Waffle 生成、键盘节点遥控、Wanderbot 真实 LaserScan 避障、传感器 rosbag 录制、SLAM Toolbox 回放、地图保存和 RViz 显示。rosbag 共 6,984 条消息、72.9 s；地图为 88×102 栅格、分辨率 0.05 m/cell。地图覆盖范围有限，后续可延长路线并重复经过已观测区域以改善完整度。无扫描、扫描超时和前方无有效测距时的安全停车由独立合成输入测试验证。
