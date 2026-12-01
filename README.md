# ROS 2 Course Labs

A collection of ROS 2 Humble course experiments, source code, launch files, documentation, and verification notes.

## Environment

- Ubuntu 22.04
- ROS 2 Humble
- TurtleBot3 Waffle
- Gazebo Classic / Nav2 where required by the individual lab

## Repository structure

```text
.
├── docs/                 # Course-wide setup and experiment index
├── labs/
│   ├── 10-30-ros-graph/  # robot_core, robot_monitor, robot_bringup and graph demos
│   ├── 11-06-patrol/     # Custom service/action patrol controller
│   ├── 11-20-nav2/       # Nav2 launch wrapper and robot_nav waypoint client
│   └── 11-27-followbot/  # Camera-based yellow-line follower
├── reports/              # Chinese report drafts and result checklists
└── scripts/              # Environment checks and helper scripts
```

## Current implementation status

- **10/30**: required `robot_core` driver/sensor/teleop, `robot_monitor/monitor`, and `robot_bringup` packages committed. Includes single-robot and `/robot_1` + `/robot_2` launch files, String readings and keyboard teleop with topic remapping.
- **11/6**: `Patrol.action`, `SwitchMode.srv`, waypoint patrol controller, standalone WASD keyboard teleop, and safety timeouts committed; CI verifies the mode-switch service and a one-waypoint action using synthetic odometry.
- **11/20**: configurable TurtleBot3 Nav2 launch wrapper and `robot_nav/nav_goals` waypoint client committed. The course map and actual navigation run remain to be verified.
- **11/27**: HSV yellow-line follower, debug image publishers, launch file, and safe-stop watchdog committed; CI verifies steering direction and line-loss stop using synthetic camera frames.

Chinese report drafts are in [reports/](reports/README.md). They intentionally leave personal details, measured results, and screenshots blank until the experiments are actually run.

See [docs/experiment-index.md](docs/experiment-index.md) for the recovered requirements and verification state.

## Checks

GitHub Actions workflows are configured to:
- compile Python source files and validate ROS package XML;
- build all source packages in an Ubuntu 22.04 / ROS 2 Humble colcon workspace;
- smoke-test the two-robot ROS graph, Patrol service/action, Follow-bot image controller, and Nav2 waypoint goal construction.

The Nav2 runtime stacks are excluded from CI dependency installation; their source wrapper and waypoint-client packages are still included in the source build. Install `turtlebot3_navigation2` and `nav2_simple_commander` in the course environment before running the Nav2 experiment.

For a local package-availability diagnostic:

```bash
bash scripts/check_environment.sh
```

## Verification policy

Each lab distinguishes between:
- source code implemented;
- build or static checks passed;
- runtime or simulation tested;
- evidence captured.

A check is not marked as passed unless it has actually been run and its result recorded. The latest CI run passed the colcon build and all four headless smoke tests. Gazebo/RViz runs, Nav2 map navigation, interactive keyboard operation, and screenshot evidence remain separate pending tasks. No simulation results or screenshots are fabricated.
