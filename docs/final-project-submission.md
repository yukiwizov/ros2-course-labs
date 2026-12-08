# 期末项目交付说明（final-project）

## 项目定位

本分支以课程 11 月 27 日实验“视觉 Follow-bot”为期末项目核心：在 Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 中使用 TurtleBot3 Waffle 相机识别黄色闭环赛道，计算图像横向误差并闭环控制 /cmd_vel。此前 10/30、11/6、11/13、11/20 实验成果保留在仓库，作为课程前置实验记录；本交付说明的主交付对象是 11/27 Follow-bot，不将未要求的历史实验误包装成同一项作业。

## 分支与安全约束

- 开发分支：final-project，从既有 main 的提交历史继续。
- 不直接修改 main，不强制移动或重写任何已有分支。
- CI 在 main 与 final-project 两个分支运行；期末开发只推送到 final-project。

## 功能实现

ROS 2 包：labs/11-27-followbot/visual_follow

- 输入：/camera/image_raw（sensor_msgs/msg/Image，sensor-data QoS）。
- 视觉处理：BGR 转 HSV、黄色阈值分割、形态学开闭运算、图像矩计算质心。
- 控制：归一化横向误差 + P 转向控制；偏差较大时降低线速度。
- 输出：/cmd_vel（geometry_msgs/msg/Twist）。
- 调试：/followbot/debug/original、/followbot/debug/mask。
- 安全：未检测到黄线、首帧未到达、图像超时均发布零速度；正常销毁节点时连续发布三次零速度。

## 环境与构建

目标环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、TurtleBot3 Waffle。

```bash
sudo apt update
sudo apt install -y ros-humble-cv-bridge python3-opencv ros-humble-rqt-image-view ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle

# 在仓库根目录执行
mkdir -p ~/lab5_ws/src
cp -a labs/11-27-followbot/visual_follow ~/lab5_ws/src/
cd ~/lab5_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select visual_follow
source install/setup.bash
```

## 课程场景启动

仓库已保存课程下发的 followbot_course/ 世界、模型和材质资源。将其放到用户主目录：

```bash
cp -a <仓库路径>/resources/11月27日实验/followbot_course "$HOME/"
```

按课程要求使用多个终端启动：

**终端 1：Gazebo server**

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=$HOME/followbot_course/models:$GAZEBO_MODEL_PATH
ros2 launch gazebo_ros gzserver.launch.py world:=$HOME/followbot_course/worlds/course_ros2.world
```

**终端 2：Gazebo GUI**

```bash
source /opt/ros/humble/setup.bash
export GAZEBO_MODEL_PATH=$HOME/followbot_course/models:$GAZEBO_MODEL_PATH
ros2 launch gazebo_ros gzclient.launch.py
```

**终端 3：机器人状态发布**

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true
```

**终端 4：生成 Waffle**

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py x_pose:=0.0 y_pose:=0.0
```

**终端 5：启动视觉巡线**

```bash
source /opt/ros/humble/setup.bash
source ~/lab5_ws/install/setup.bash
ros2 launch visual_follow follow_line.launch.py
```

检查图像和速度：

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /cmd_vel
ros2 run rqt_image_view rqt_image_view
```

在 rqt_image_view 中分别查看 /followbot/debug/original 与 /followbot/debug/mask。

## 已有验证与证据

以下是可追溯的 GitHub Actions 结果，不等同于用户个人电脑上的现场演示：

- ROS 2 Humble 全量 colcon 构建与 smoke tests：以本分支最近一次 Actions 运行结果为准。
- Follow-bot 合成图像测试：左右两侧转向方向、原图与 mask 调试话题、丢线停车、相机超时停车。
- [Gazebo Classic Follow-bot 集成运行](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46901596335)：成功；938 帧相机图像、855 条 /cmd_vel、1,323 个里程计样本、累计路径 5.161 m。
- 扰动：通过 Gazebo /set_entity_state 服务施加 0.18 m 横向位移和 0.15 rad 航向偏差；之后 186/186 帧 mask 有效，继续前进 1.322 m，结果 PASS。
- 真实图像、轨迹图、CSV 和日志位于该 workflow 的 artifact lab-11-27-followbot-gazebo-evidence。本地整理的交付 ZIP 也包含其中关键 PNG 和文本记录。

**诚实性说明：** 自动化扰动使用 Gazebo 状态服务，不声称是人工点击 GUI Move / Rotate 工具。若教师要求明确展示 GUI 操作，请在课程电脑上实际执行 Move / Rotate 并补拍截图。合成图像测试验证了丢线/相机超时停车；现场还应确认机器人在 GUI 中确实停止。

## 最终提交材料

期末压缩包建议至少包含：

1. src/visual_follow/ 完整 ROS 2 功能包；
2. followbot_course/ 仿真 world/model/material 资源；
3. 中文实验报告 reports/11-27-followbot-zh.md；
4. 原始相机、标注中心、二值 mask、轨迹图等真实 Gazebo 截图；
5. followbot_metrics.txt、followbot_disturbance.txt 与轨迹 CSV；
6. 本说明或简要 README。

报告中的姓名、学号、个人实验日期需由提交者填写。文件名按课程要求改为“学号+姓名”。不要把 build/、install/、log/ 等生成目录放进源码提交包。

## 个人提交前最后检查

- [ ] 填写姓名、学号和个人实验日期。
- [ ] 在目标 Ubuntu 22.04 / ROS 2 Humble 环境重新构建。
- [ ] 运行闭环巡线，确认相机帧率与黄色 mask 正常。
- [ ] 实际使用 Gazebo GUI Move / Rotate 扰动并拍摄现场截图（如课程要求现场 GUI 操作）。
- [ ] 实际遮挡/移开黄线，确认 /cmd_vel 归零。
- [ ] Ctrl+C 退出节点，确认底盘停止。
- [ ] 检查压缩包只包含源代码、报告、真实证据和必要仿真资源。
