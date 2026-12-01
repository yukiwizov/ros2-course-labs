# Environment Setup

## Baseline

The course environment discussed so far is:

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic for labs that explicitly require it

The exact package versions and TurtleBot3 model should be recorded from the course handout and the machine used for verification.

## General checks

Run these commands in a terminal:

```bash
lsb_release -a
printenv ROS_DISTRO
which ros2
ros2 doctor --report
```

Expected baseline: Ubuntu 22.04 and ROS distribution `humble`.

## Workspace conventions

Use a separate colcon workspace per lab when the course requires independent deliverables. Do not commit generated `build/`, `install/`, or `log/` directories.

## Reproducibility

For each lab, record:
- required apt packages;
- ROS environment setup commands;
- build commands;
- launch/run commands;
- expected topics, nodes, and observable behavior;
- actual verification results and evidence.
