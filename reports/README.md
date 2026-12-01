# 实验报告

本目录存放课程实验的中文报告初稿。请在本地完成真实运行后补充个人信息、终端输出、仿真截图和实验现象。

## 报告列表

- [10 月 30 日：ROS 2 通信图与命名空间](10-30-ros-graph-zh.md)
- [11 月 6 日：巡逻机器人 Service / Action](11-06-patrol-zh.md)
- [11 月 20 日：Nav2 导航](11-20-nav2-zh.md)
- [11 月 27 日：视觉 Follow-bot](11-27-followbot-zh.md)

## 提交前检查

- [ ] 填写姓名、学号、实验日期与环境版本
- [ ] 在目标 ROS 2 Humble 环境中构建并运行程序
- [ ] 将真实终端输出和关键仿真截图插入报告
- [ ] 将“待验证”项目改为实际观察结果，不要保留未经验证的结论
- [ ] 检查截图中没有无关个人信息

> CI 已通过源码构建，以及 10/30 ROS graph、11/6 Patrol Service/Action、11/27 Follow-bot 合成图像、11/20 Nav2 waypoint goal 构造，以及 10/30、11/6 两个键盘 teleop 的 PTY 输入/输出 headless smoke tests。它们不等于 Gazebo / RViz 仿真通过；报告仍须补充真实仿真现象、Nav2 地图导航、交互键盘测试和截图。
