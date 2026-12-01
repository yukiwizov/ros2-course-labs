# Environment Setup

## Baseline
The course target is Ubuntu 22.04 (Jammy), ROS 2 Humble, TurtleBot3 Waffle and Gazebo Classic for the labs that require simulation.

## Install the course runtime dependencies
After configuring the ROS 2 Humble apt repository and sourcing the ROS environment, install the packages used across the experiments:

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  python3-opencv ros-humble-cv-bridge ros-humble-rqt-image-view \
  ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-navigation2 ros-humble-nav2-simple-commander \
  ros-humble-slam-toolbox ros-humble-nav2-map-server
```

Set the TurtleBot3 model in every terminal that launches or controls the robot:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
```

If rosdep has not been initialized on this machine, run `sudo rosdep init` once, then `rosdep update`.

## General checks

Run these commands in a terminal:

```bash
lsb_release -a
printenv ROS_DISTRO
which ros2
ros2 doctor --report
bash scripts/check_environment.sh
```

Expected baseline: Ubuntu 22.04 and ROS distribution `humble`. The repository diagnostic also checks Gazebo Classic, TurtleBot3, Nav2, SLAM Toolbox, cv_bridge, rqt_image_view, Python modules, and expected course map locations. Missing map files are warnings until Lab 11/13 generates them.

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
