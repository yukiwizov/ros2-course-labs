# 实验报告

本目录存放五份中文实验报告。自动化 ROS 2 构建与 headless 仿真证据已写入相应报告；提交前仍需填写姓名、学号，并确认教师要求的个人现场截图是否另有要求。

## 报告列表

- [10 月 30 日：ROS 2 通信图与命名空间](10-30-ros-graph-zh.md)
- [11 月 6 日：巡逻机器人 Service / Action](11-06-patrol-zh.md)
- [11 月 13 日：键盘遥控、Wanderbot 与离线建图](11-13-teleop-wander-mapping-zh.md)
- [11 月 20 日：Nav2 导航](11-20-nav2-zh.md)
- [11 月 27 日：视觉 Follow-bot](11-27-followbot-zh.md)

## 提交前检查

- [ ] 填写姓名、学号、实验日期与环境版本
- [ ] 在目标 ROS 2 Humble 环境中构建并运行程序
- [ ] 将真实终端输出和关键仿真截图插入报告
- [ ] 将“待验证”项目改为实际观察结果，不要保留未经验证的结论
- [ ] 检查截图中没有无关个人信息

> CI 的 headless smoke tests 只验证源码逻辑；本仓库另有独立 Gazebo Classic workflow 实际运行建图、Nav2 和 Follow-bot，并将地图、rosbag、图像与日志保存为 Actions artifacts。10/30 与 11/6 的运行证据也已保存为 artifacts。请在提交前填写个人信息，并核对自动化截图是否满足课程对本机交互截图的要求。


## 自动打包

仓库根目录的 `scripts/package_submission.py` 可以按实验分别打包源码与报告。最终打包时提供真实截图目录；11/13 与 11/20 还需提供真实 `map.pgm` 和 `map.yaml`。使用 `--strict` 可阻止缺少这些材料时生成“完整”提交包。详见仓库根目录 README。
