# Lab 11/20 — TurtleBot3 Waffle Map-Based Navigation with Nav2

## Implementation

The `course_nav2` package provides a thin launch wrapper around the official `turtlebot3_navigation2` launch file. It exposes the map path and simulation-clock setting without copying or silently changing the upstream TurtleBot3 Nav2 parameters.

The exact map source, map filename, world, waypoint list, required screenshots, and any custom Nav2 parameter overrides must match the original assignment.

## Environment

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
```

## Build

Copy `course_nav2` into the source directory of the course workspace, then:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select course_nav2
source install/setup.bash
```

## Map creation (when required by the assignment)

If the assignment requires creating a map with the TurtleBot3 Cartographer workflow:

```bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

After covering the required area and confirming the map topic:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/map
```

Store the required map files under this lab's `maps/` directory. Do not commit unrelated maps or generated workspace output.

## Navigation

Start the course simulator and set the robot's initial pose as required. Then run the course wrapper:

```bash
ros2 launch course_nav2 navigation.launch.py map:=/absolute/path/to/map.yaml use_sim_time:=True
```

The wrapper delegates to the installed `turtlebot3_navigation2` launch file. If the course provides custom parameters, use its specified launch/configuration rather than assuming the upstream defaults are sufficient.

## Verification checklist

- [ ] The expected map is loaded and visible.
- [ ] The robot's initial pose is set in the map frame.
- [ ] Localization converges and the robot pose tracks the simulated robot.
- [ ] Nav2 lifecycle nodes become active.
- [ ] A goal can be sent in RViz and the robot plans a path.
- [ ] The robot reaches the required goal(s) without collision.
- [ ] Required screenshots and report are captured.

## Useful inspection commands

```bash
ros2 node list
ros2 topic list
ros2 lifecycle nodes
ros2 topic echo /amcl_pose
ros2 topic echo /tf
ros2 action list
```

## Verification status

The launch wrapper source is committed. Its build, the course map, localization, and simulation checks have not been run in this environment.
