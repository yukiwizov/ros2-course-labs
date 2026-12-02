# 11/13：键盘遥控、Wanderbot 与离线建图

本实验按原始讲义分为三部分。ROS 包位于 `robot_lab/`，运行时依赖 TurtleBot3 Waffle、ROS 2 Humble 和 Gazebo Classic。

## 1. 构建

```bash
source /opt/ros/humble/setup.bash
cd ~/lab3_ws
colcon build --symlink-install --packages-select robot_lab
source install/setup.bash
```

## 2. 键盘遥控

终端 A（保持焦点在该终端）：

```bash
ros2 run robot_lab key_publisher
```

终端 B：

```bash
ros2 run robot_lab keys_to_twist
```

按键：`w` 前进、`x` 后退、`a` 左转、`d` 右转、`s` 停止。节点以 10 Hz 发布速度，线速度/角速度分别经过加速度限幅。参数示例：

```bash
ros2 run robot_lab keys_to_twist --ros-args \
  -p linear_scale:=0.1 -p angular_scale:=0.4 \
  -p linear_accel:=0.1 -p angular_accel:=0.3
```

监控：

```bash
timeout 5 ros2 topic hz /cmd_vel
timeout 5 ros2 topic echo /keys
```

## 3. Wanderbot 自动避障

停止键盘遥控节点后运行：

```bash
ros2 run robot_lab wander
```

节点订阅 `/scan`，取正前方默认 ±15° 范围内有效测距的最小值。小于 `safe_distance`（默认 0.8 m）或前进超过 `forward_seconds`（默认 30 s）时转入原地旋转；旋转达到 `spin_seconds`（默认 3 s）后恢复前进。所有速度参数均可通过 ROS 参数调整。另设 `scan_timeout`（默认 0.5 s）：若未收到 LaserScan、扫描数据过期，或前方扇区没有任何有效读数，节点立即发布零速度；未知空间不会被当成畅通道路。

```bash
ros2 param set /wander safe_distance 0.5
ros2 topic echo /cmd_vel
```

## 4. rosbag 离线建图

这一步必须使用真实 Gazebo 传感器数据，CI 不会伪造地图。先启动 TurtleBot3 仿真：

```bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

确认 `/scan`、`/odom`、`/tf`、`/tf_static` 正常后，启动键盘遥控并慢速覆盖场地、重复经过同一区域，同时录包：

```bash
ROS2_COURSE_LABS=~/ros2-course-labs  # 改成仓库实际克隆路径
ros2 bag record --use-sim-time --qos-profile-overrides-path "$ROS2_COURSE_LABS/labs/11-13-teleop-wander/rosbag_qos.yaml" -o scan_demo /scan /tf /tf_static /odom
```

录包必须加 `--use-sim-time`，让 rosbag 使用 Gazebo `/clock` 作为消息记录时间，才能与回放时的 `--clock` 保持一致；QoS 覆盖文件让 `/scan` 使用 sensor-data 兼容的 best-effort，并让 `/tf_static` 使用 transient-local，减少静态 TF 在录包开始前已发布而未被记录的风险。结束录制后检查：

```bash
ros2 bag info scan_demo
python3 "$ROS2_COURSE_LABS/scripts/validate_rosbag.py" scan_demo
```

关闭 Gazebo 和遥控节点，启动 SLAM Toolbox 与 RViz：

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
rviz2 --ros-args -p use_sim_time:=true
```

RViz 的 Fixed Frame 设为 `map`，添加 Map（`/map`）和 LaserScan（`/scan`）。SLAM Toolbox 和 RViz 都要使用仿真时间；`ros2 bag play --clock=20` 会在回放时发布 `/clock`，录包列表本身不需要包含 `/clock`。另一个终端回放：

```bash
ros2 bag play --clock=20 scan_demo
```

回放完成后保持 SLAM Toolbox 运行并保存地图：

```bash
mkdir -p ~/lab3_ws
ros2 run nav2_map_server map_saver_cli -f ~/lab3_ws/map
```

应生成 `~/lab3_ws/map.pgm` 和 `~/lab3_ws/map.yaml`。运行 `python3 "$ROS2_COURSE_LABS/scripts/validate_nav_map.py" ~/lab3_ws/map.yaml` 检查 YAML、相对图片路径及 PGM 结构。提交前将真实生成的两个文件、rosbag（若课程要求）和 RViz 截图归档；不要提交 build/install/log。

## 5. 验证边界

GitHub CI 只验证键位映射、加速度限幅、LaserScan 前向扇区筛选、无效/未知测距时的安全停车和避障状态切换。Gazebo 键盘驾驶、真实避障行为、bag 录制与 SLAM 地图质量必须在课程 ROS 2 环境实测。


## Bag 与地图预检工具

在仓库根目录（包含 scripts/ 目录的 ros2-course-labs 克隆目录）运行：

```bash
sudo apt install python3-yaml
python3 scripts/validate_rosbag.py ~/lab3_ws/scan_demo
python3 scripts/validate_nav_map.py ~/lab3_ws/map.yaml
```

rosbag 检查器会核对 `/scan`、`/tf`、`/tf_static`、`/odom` 的类型、消息数量及 bag 数据文件是否存在；地图检查器会解析 PGM 头部和像素数据长度。它们只做结构预检，不代表 SLAM 回放成功或地图几何质量合格。


## Automated Gazebo evidence

The repository's **Gazebo mapping integration** workflow builds and runs the actual `robot_lab` nodes in a headless TurtleBot3 Waffle simulation. It records a real `/scan /tf /tf_static /odom /cmd_vel` rosbag, runs Wanderbot and the PTY keyboard publisher plus Twist converter, replays the bag through SLAM Toolbox, saves and validates `map.pgm/map.yaml`, and captures RViz and terminal evidence.

The uploaded workflow artifact contains `wander_metrics.txt`, `keyboard_teleop_metrics.txt`, the corresponding command CSVs and screenshots (`wander_cmd_vel.png`, `wander_rotate.png`, `keyboard_forward.png`, `keyboard_rotate_left.png`, `keyboard_rotate_right.png`), `rosbag_info.png`, `rviz_map.png`, the saved map and the rosbag directory. The scripted square path is only used to add mapping coverage; it is not a substitute for the keyboard or Wanderbot tests.

The successful mapping workflow artifact is also consumed by the separate Nav2 Gazebo integration workflow, which validates map loading, AMCL initialization and a navigation goal using this exact generated map.
