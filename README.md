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
│   ├── 11-13-teleop-wander/ # Keyboard teleop, Wanderbot and mapping workflow
│   ├── 11-20-nav2/       # Nav2 launch wrapper and robot_nav waypoint client
│   └── 11-27-followbot/  # Camera-based yellow-line follower
├── reports/              # Chinese report drafts and result checklists
└── scripts/              # Environment checks and helper scripts
```

## Current implementation status

- **10/30**: required `robot_core` driver/sensor/teleop, `robot_monitor/monitor`, and `robot_bringup` packages committed. Includes single-robot and `/robot_1` + `/robot_2` launch files, String readings, keyboard teleop with topic remapping, and a `teleop_fanout` relay so one unchanged ground-station node can command both robots at once.
- **11/6**: `Patrol.action`, `SwitchMode.srv`, dedicated Action/Service clients, a 2-D constant-speed point-robot patrol controller, planar WASD keyboard teleop, pause/resume mode switching, 1 Hz distance status, and safety timeouts committed; CI verifies the planar motion model, accumulated odometry distance, dedicated clients, and PTY input.
- **11/13**: `robot_lab` now implements the handout's key mapping, acceleration-limited `keys_to_twist`, and two-state LaserScan Wanderbot. A bag/SLAM Toolbox mapping procedure and Chinese report are included; real bag capture and map files still require the course Gazebo environment.
- **11/20**: configurable TurtleBot3 Nav2 launch wrapper and `robot_nav/nav_goals` cyclic waypoint patrol client committed. The course map and actual navigation run remain to be verified.
- **11/27**: HSV yellow-line follower, debug image publishers, launch file, and safe-stop watchdog committed; CI verifies both steering directions, original/mask debug images, line-loss stop, and camera timeout using synthetic camera frames.

Chinese report drafts are in [reports/](reports/README.md). They intentionally leave personal details, measured results, and screenshots blank until the experiments are actually run.

See [docs/experiment-index.md](docs/experiment-index.md) for the recovered requirements and verification state.

## Checks

GitHub Actions workflows:
- compile Python source files and validate ROS package XML;
- build all source packages in an Ubuntu 22.04 / ROS 2 Humble colcon workspace;
- smoke-test the two-robot ROS graph, one-to-many dual-robot teleop fanout, Patrol service/action and planar controller, 11/13 keyboard mapping and Wanderbot logic, Follow-bot image controller, Nav2 waypoint goal construction, and PTY-based keyboard teleop nodes.

The full Nav2 runtime and TurtleBot3 navigation launch stack are excluded from CI; CI installs `nav2_simple_commander` to exercise the waypoint client. Install `turtlebot3_navigation2`, `nav2_simple_commander`, Gazebo, and the course map in the course environment before the full Nav2 experiment.

For a local package-availability diagnostic:

```bash
bash scripts/check_environment.sh
```

## Verification policy

Each lab distinguishes between source code implemented, build or static checks passed, runtime or simulation tested, and evidence captured. Headless tests do not substitute for Gazebo/RViz simulation, map-based Nav2 navigation, manual operation on the user's course machine/robot, or screenshot evidence. No simulation results or screenshots are fabricated.


## Prepare per-experiment submission archives

The repository includes a ZIP packager that copies only the required source packages and the matching Chinese report, excluding generated build folders. It can also attach the real map, rosbag and screenshots supplied from the course machine.

Create draft archives:

```bash
python3 scripts/package_submission.py --student-id YOUR_ID --name YOUR_NAME --lab all
```

For labs 11/13, 11/20 and 11/27, the original handouts request the complete workspace source. Put each workspace's `src` directory under a matching subfolder in `~/lab-workspace-sources` (for example `11-13/src`, `11-20/src`, `11-27/src`). For final material checks, organize real screenshots in folders named `10-30`, `11-06`, `11-13`, `11-20`, and `11-27` under one evidence directory. The 11/13 and 11/20 labs also require the actual `map.pgm` and `map.yaml` from `~/lab3_ws`:

```bash
python3 scripts/package_submission.py \
  --student-id YOUR_ID --name YOUR_NAME --lab all \
  --map-dir ~/lab3_ws --bag-dir ~/lab3_ws/scan_demo \
  --evidence-dir ~/lab-evidence \
  --workspace-source-dir ~/lab-workspace-sources --strict
```

The strict mode refuses final packaging if required screenshots, real maps, required source packages, or filled report sections are missing. The packager never creates simulated evidence or placeholder maps. Replace the example student information and inspect every archive before uploading it.For the 11/13, 11/20 and 11/27 labs, the packager automatically includes every required source package from this repository. If you made additional local changes outside the repository, you may optionally provide a workspace source directory using `--workspace-source-dir`. Organize real screenshots in folders named `10-30`, `11-06`, `11-13`, `11-20`, and `11-27` under one evidence directory. The 11/13 and 11/20 labs also require the actual `map.pgm` and `map.yaml` from `~/lab3_ws`:
The strict mode refuses final packaging if required screenshots, real maps, complete workspace sources, or filled report sections are missing. The packager never creates simulated evidence or placeholder maps. Replace the example student information and inspect every archive before uploading it.
