# Lab 11/6 — Service and Action Patrol Robot

This implementation uses two ROS 2 packages:

- `patrol_interfaces`: custom `Patrol.action` and `SwitchMode.srv`.
- `patrol_robot`: waypoint patrol action server, mode-switch service, dedicated Action/Service clients, keyboard command publisher, and 1 Hz pose/mode/distance status.

## Interfaces

### `Patrol.action`

Goal:
```text
geometry_msgs/Point[] points
```

Result:
```text
bool success
string message
```

Feedback:
```text
int32 reached_index
geometry_msgs/Point point_arrived
string status
```

### `SwitchMode.srv`

Request: `bool keyboard_control`

Response: `string message`

## Topics and services

| Name | Type | Purpose |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Robot pose input |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Controller output |
| `/teleop/cmd_vel` | `geometry_msgs/msg/Twist` | Keyboard teleop input (forwarded only in keyboard mode) |
| `/patrol/pose` | `geometry_msgs/msg/PoseStamped` | Pose status, 1 Hz |
| `/patrol/mode` | `std_msgs/msg/String` | Current mode, 1 Hz |
| `/switch_mode` | `patrol_interfaces/srv/SwitchMode` | Switch control mode |
| `/patrol` | `patrol_interfaces/action/Patrol` | Execute waypoint sequence |

All names are ROS names and can be remapped or placed under a namespace at launch time.

## Build

From the lab workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to patrol_robot
source install/setup.bash
```

Build the interface package first (or use `--packages-up-to` as above, with both packages in the same workspace).

## Run

Start the robot simulation and ensure `/odom` is publishing. Then run the patrol server:

```bash
ros2 run patrol_robot patrol_node
```

Start the Action client in another terminal. It sends a configurable sequence of `(x,y)` waypoint pairs and continues cycling after each successful sequence:

```bash
ros2 run patrol_robot patrol_goal_client --ros-args \
  -p waypoints:="[1.0, 0.0, 1.0, 1.0, 0.0, 1.0]"
```

To take manual control while that Action is active, switch modes and start the keyboard publisher:

```bash
ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=true
ros2 run patrol_robot patrol_keyboard_teleop
```

W/S move along the X axis and A/D move left/right along the Y axis; space stops and Q exits. The node repeats the current command while key-repeat events arrive, then sends zero velocity after a 0.65-second key-input timeout.

Switch back to automatic mode. The active Action pauses during manual control and resumes toward the same waypoint using the latest odometry:

```bash
ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=false
```

The server publishes `/patrol/pose` and `/patrol/mode` at 1 Hz and logs X/Y position, mode, and accumulated odometry distance to the console.
## Safety and limitations

- Automatic patrol moves at constant planar speed toward the next waypoint, with zero angular velocity. Switching to keyboard mode pauses the active Action; switching back to automatic mode resumes toward the same waypoint. The 1 Hz status output reports X/Y position, mode, and accumulated odometry distance. The controller stops on action completion, cancellation, or stale odometry.
- The course's point-robot model uses `Twist.linear.x` and `Twist.linear.y` as planar velocities; it intentionally does not model robot heading or angular velocity. It is not Nav2.
- The lab has not been built or run against the course simulator in this environment. Confirm the simulator's odometry frame, robot namespace, and teleop topic against the original handout before claiming runtime success.
- Do not commit generated `build/`, `install/`, or `log/` directories.
