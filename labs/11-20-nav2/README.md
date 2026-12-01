# Lab 11/20 — TurtleBot3 Waffle Map-Based Navigation with Nav2

## Scope

Prepare a map, bring up localization and the Nav2 navigation stack, send navigation goals, and verify the TurtleBot3 Waffle reaches its goals in the course simulation.

The exact map source, map filename, world, waypoint list, required screenshots, and parameter overrides must match the original assignment. They are intentionally not guessed in this scaffold.

## Environment

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
```

Check that the relevant packages are installed:

```bash
ros2 pkg prefix nav2_bringup
ros2 pkg prefix turtlebot3_navigation2
ros2 pkg prefix turtlebot3_cartographer
```

If the assignment requires creating a map with the TurtleBot3 Cartographer workflow, the usual launch pattern is:

```bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
```

Save a map only after checking that the map topic is correct and the robot has covered the required area:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/map
```

This produces map image/metadata files. Store the assignment's required map in this lab's `maps/` directory, not in a generated workspace directory.

## Navigation bringup

With the course simulator already running and the correct map available:

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/map.yaml
```

If the course supplies a custom Nav2 parameter file or launch file, use that instead of the package default. Do not mix real-time and simulation clocks.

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

## Implementation status

This directory currently documents the reproducible workflow only. No map or custom Nav2 configuration has been committed because those artifacts must match the course-provided world and acceptance criteria. Build, localization, and simulation checks have not been run.
