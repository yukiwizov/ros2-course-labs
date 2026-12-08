# Autonomous Inspection Robot — Final Project

This workspace contains the final-project implementation, separate from the earlier
11/06 point-robot patrol exercise and 11/27 visual Follow-bot experiment.

## Architecture

- `inspection_interfaces`: one custom `.action` and one custom `.srv`.
- `inspection_robot/inspection_scheduler`: serializes requests, drives Nav2 through
  `/navigate_to_pose`, invokes the station inspection service, publishes feedback,
  returns to the initial AMCL pose, and records every state transition.
- `inspection_robot/inspection_station_task`: independent inspection service that
  checks the freshness and validity of incoming LaserScan data.
- `inspection_robot/inspection_cli`: one CLI with `submit`, `status`, and `cancel`
  subcommands.

The scheduler rejects a second task while one is active. A failed station navigation
or inspection is retried according to `recovery_attempts`; if it still fails, that
station is recorded as skipped/failed and the scheduler continues to later stations.
A cancellation request cancels the active Nav2 goal before the scheduler returns to
IDLE. The scheduler requires an AMCL initial pose before accepting a task because
the task always returns to its starting pose.

## Interfaces

### `Inspection.action`

Goal:
- `station_names: string[]`: station labels, in execution order.
- `station_poses: geometry_msgs/PoseStamped[]`: map-frame navigation targets; the
  array length must match `station_names` and contain at least three entries.

Result:
- `success`: true only if every station check and the return navigation succeed.
- `summary`: concise overall outcome.
- `station_results: string[]`: per-station inspection or recovery outcome.

Feedback:
- `state`: current scheduler state.
- `completed_stations`, `total_stations`: progress counters.
- `current_station`: station currently being processed, or START on return.
- `detail`: current operation/result detail.

### `RobotStatus.srv`

Request `command`: `query`, `enable`, or `disable`.

Response:
- `success`: whether the requested operation was accepted.
- `state`: current scheduler state.
- `accepting_tasks`: whether a new inspection goal can be accepted.
- `message`: human-readable status.

## State machine

- `IDLE -> NAVIGATING`: a valid action goal is accepted and the first station is selected.
- `NAVIGATING -> INSPECTING`: Nav2 reports that the station goal succeeded.
- `NAVIGATING -> RECOVERING`: Nav2 is unavailable, rejects the goal, times out, or reports failure.
- `RECOVERING -> NAVIGATING`: a configured retry is attempted.
- `RECOVERING -> NAVIGATING` (next station): retries are exhausted; the station is recorded as skipped.
- `INSPECTING -> RECOVERING`: station service is unavailable, stale sensor data is received, or the check fails.
- `RECOVERING -> INSPECTING`: a configured inspection retry is attempted.
- `INSPECTING -> NAVIGATING`: inspection finishes and the next station is selected.
- `NAVIGATING/INSPECTING/RECOVERING -> RETURNING`: all requested stations have been processed.
- `RETURNING -> IDLE`: the initial AMCL pose is reached, or the task terminates with a recorded return failure.
- `any active state -> IDLE`: client cancellation is accepted, the active Nav2 goal is canceled, and the scheduler releases its task lock.

Every transition is emitted as a `[STATE]` log record. A second goal received while
active is rejected; it never runs a second controller concurrently.

## Build

Requires Ubuntu 22.04, ROS 2 Humble, Nav2, TurtleBot3 Gazebo, and the course map:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-nav2-msgs ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-navigation2 ros-humble-sensor-msgs ros-humble-std-srvs
mkdir -p ~/final_ws/src
# Copy this repository's final_ws/src/* into ~/final_ws/src/
cd ~/final_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Terminal 1 — Gazebo:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

Terminal 2 — Nav2 using the map produced in the earlier mapping experiment:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=true map:=$HOME/lab3_ws/map.yaml
```

Set the robot's initial pose in RViz with **2D Pose Estimate**. Wait for AMCL and
Nav2 lifecycle nodes to become active.

Terminal 3 — inspection scheduler and station task:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
ros2 launch inspection_robot inspection.launch.py
```

Terminal 4 — query status:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
ros2 run inspection_robot inspection_cli status query
```

Submit at least three reachable map-frame stations. Replace the sample coordinates
with points verified on the course map:

```bash
ros2 run inspection_robot inspection_cli submit \
  --stations "A:x1,y1,yaw1;B:x2,y2,yaw2;C:x3,y3,yaw3" \
  --ros-args -p use_sim_time:=true
```

Other client commands:

```bash
ros2 run inspection_robot inspection_cli status disable
ros2 run inspection_robot inspection_cli status enable
ros2 run inspection_robot inspection_cli cancel
```

## Important verification boundary

The source package and interfaces are provided here, but a successful colcon build
and a real three-station TurtleBot3/Nav2 run must be verified in the target ROS 2
Humble environment with the actual course map. Do not use arbitrary coordinates as
evidence of successful navigation. Capture the terminal state log, action feedback
and result, station LaserScan results, and RViz/Gazebo screenshots during that run.
