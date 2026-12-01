# Lab 11/20 — TurtleBot3 Waffle Map-Based Navigation with Nav2

## Required packages

- `course_nav2`: launch wrapper around the upstream TurtleBot3 Navigation2 launch.
- `robot_nav`: `nav_goals` waypoint client using `nav2_simple_commander.BasicNavigator`.

## Environment and map

Use TurtleBot3 Waffle and the course workspace `~/lab3_ws`.

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
```

The map files must be colocated:

```text
~/lab3_ws/map.pgm
~/lab3_ws/map.yaml
```

The `image:` field in `map.yaml` must refer to `map.pgm` (relative to the YAML file is recommended). The map is course-generated and is intentionally not fabricated or included in this repository.

## Build

Copy both `course_nav2` and `robot_nav` into `~/lab3_ws/src/`, then:

```bash
cd ~/lab3_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to robot_nav course_nav2
source install/setup.bash
```

The runtime packages `turtlebot3_navigation2` and `nav2_simple_commander` must be installed in the ROS 2 environment.

## Start simulation and navigation

Terminal 1 — Gazebo world:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Terminal 2 — Nav2:

```bash
source /opt/ros/humble/setup.bash
source ~/lab3_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch course_nav2 navigation.launch.py use_sim_time:=true map:=$HOME/lab3_ws/map.yaml
```

The equivalent upstream launch entry point is `navigation2.launch.py`; the course wrapper forwards the map path and simulation clock argument.

In RViz:
1. Use **2D Pose Estimate** to set the robot's initial pose on the map.
2. Use **Nav2 Goal** to send a navigation goal.
3. Observe localization, planning, controller behavior and arrival.

## Required graph/topic checks

Verify the following interfaces during the experiment:

- Action: `/navigate_to_pose`
- RViz goal topic: `/goal_pose`
- Initial pose: `/initialpose`
- Global and local costmaps (commonly `/global_costmap/costmap` and `/local_costmap/costmap`)
- Global plan: `/plan`
- Local plan: `/local_plan`

Useful commands:

```bash
ros2 action list
ros2 topic list
ros2 topic info /goal_pose --verbose
ros2 topic echo /initialpose
ros2 topic echo /plan
ros2 topic echo /local_plan
ros2 lifecycle nodes
```

Exact costmap topic names can be namespaced by the upstream launch configuration; inspect `ros2 topic list` rather than assuming a namespace.

## Waypoint client

Run after Nav2 is active:

```bash
ros2 run robot_nav nav_goals --ros-args -p use_sim_time:=true -p waypoints:="[0.5, 0.0, 0.0, 1.0, 0.0, 1.57]"
```

The node must use the same ROS clock as Nav2. In Gazebo, keep `-p use_sim_time:=true`; otherwise the goal timestamp can be in wall-clock time while Nav2 and TF use simulation time. The parameter is a flattened sequence of `x, y, yaw` triples in the map frame. Replace the sample coordinates with reachable positions on the actual map. The node provides:

- `build_goal(x, y, yaw)`: constructs a `PoseStamped` goal and yaw quaternion.
- `feedback_cb(feedback)`: reports navigation feedback while a goal is active.
- `result_cb(result)`: reports success, cancellation or failure.
- `nav_goals`: sends waypoints sequentially in a continuous loop, wrapping from the last point back to the first; it stops the patrol if a navigation task fails or is canceled.

## Verification checklist

- [ ] Map YAML loads its corresponding PGM image.
- [ ] Gazebo Waffle and simulated clock are available.
- [ ] Initial pose is set and localization converges.
- [ ] Nav2 lifecycle nodes become active.
- [ ] `/navigate_to_pose` action is available.
- [ ] `/plan`, `/local_plan` and costmaps update.
- [ ] RViz goal succeeds.
- [ ] `robot_nav/nav_goals` reports feedback and a terminal result.
- [ ] Required screenshots and report are captured.

## Verification status

The source wrapper and waypoint client are committed. The course map, build, Nav2 runtime and Gazebo behavior still require execution in the target Ubuntu environment.

## Validate the map before starting Nav2

After generating the real map in Lab 11/13, validate the YAML-to-image reference and core occupancy metadata before launching Nav2:

```bash
sudo apt install python3-yaml
python3 scripts/validate_nav_map.py ~/lab3_ws/map.yaml
```

The checker verifies YAML metadata, the referenced image path, positive resolution, a three-number origin, ordered occupancy thresholds, `negate`/`mode`, and PGM structure (P2/P5 header, dimensions and pixel-data length). It does not certify map quality or replace loading the map in Nav2.
