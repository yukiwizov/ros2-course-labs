# 实验报告：键盘遥控、Wanderbot 自动避障与离线建图

**姓名：**（填写）  
**学号：**（填写）  
**实验日期：**（填写）  
**环境：** Ubuntu 22.04 / ROS 2 Humble / TurtleBot3 Waffle / Gazebo Classic（填写实际版本）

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
| Gazebo 中键盘驾驶（课程 key_publisher + keys_to_twist） | （仍需在课程环境实测；CI 当前模拟轨迹使用专用驱动脚本） |
| Gazebo 中 Wanderbot 节点实际避障 | （仍需在课程环境实测；合成 LaserScan 控制逻辑已通过 CI） |
| Gazebo 中真实模拟传感器 rosbag 录制 | GitHub Actions Gazebo Classic：已录得 2,706 条消息（/scan 162、/odom 956、/tf 1,587、/tf_static 1）；bag metadata 预检通过 |
| SLAM Toolbox 离线建图 | （待在课程环境实测） |
| map.pgm / map.yaml 保存及 PGM 结构预检 | （待附真实文件；可用 validate_nav_map.py 检查） |

**截图 1：** 键盘遥控时的 Gazebo 与 /cmd_vel 输出  
**截图 2：** Wanderbot 接近障碍物时的避障过程  
**截图 3：** rosbag info 输出  
**截图 4：** RViz 中回放构建的地图  
**附件：** 实际生成的 map.pgm、map.yaml（不得用示例或合成图替代）

## 五、思考题

### 1. occupied_thresh / free_thresh 判断什么？黑、白、灰分别表示什么？

YAML 中的 `occupied_thresh` 和 `free_thresh` 是将图像像素值转换为占据概率时使用的阈值：超过占据阈值的栅格判为占据，低于空闲阈值的栅格判为空闲，两者之间属于未知区域。常见地图配色中，黑色表示占据，白色表示空闲，灰色表示未知；具体像素到占据概率的映射还受 `negate` 参数影响，应结合实际 YAML 一起解释。

### 2. 为什么慢速、覆盖全场并重复经过同一地点？只原地转圈会怎样？

慢速有助于降低运动畸变和里程计误差对扫描匹配的影响；覆盖全场能提供足够的空间观测；重复经过同一地点能形成回环约束，帮助校正累计漂移。若只在原地旋转，传感器主要观测机器人周围同一位置的角向环境，缺少平移视差，难以得到完整、可靠的场地占据栅格地图。

### 3. 用录好的 bag 离线建图有什么好处？

录包将传感器数据、TF 和里程计固定下来，便于反复回放、调整 SLAM 参数并比较结果；调试时不必每次重新驾驶采集，也更容易复现实验。离线回放仍需正确处理仿真时间（`/clock`）和 TF 时间戳。

## 六、实验总结

（结合真实运行结果填写：键盘输入响应、加速度限制效果、避障切换表现、地图覆盖范围、回环效果及误差来源。）
