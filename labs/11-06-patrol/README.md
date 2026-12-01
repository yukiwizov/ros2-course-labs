# Lab 11/6 — Service and Action Patrol Robot

This implementation uses two ROS 2 packages:

- `patrol_interfaces`: custom `Patrol.action` and `SwitchMode.srv`.
- `patrol_robot`: waypoint patrol action server, mode-switch service, keyboard command relay, and 1 Hz pose/mode status publishers.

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
geometry_msgs/Point reached_point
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

Start the robot simulation and ensure `/odom` is publishing. Then run:

```bash
ros2 run patrol_robot patrol_node
```

Switch to keyboard control:

```bash
ros2 service call /switch_mode patrol_interfaces/srv/SwitchMode "{keyboard_control: true}"
```

In a separate interactive terminal, start the included keyboard node:

```bash
ros2 run patrol_robot patrol_keyboard_teleop
```

Hold W/S to move forward/backward and A/D to rotate; space stops and Q exits. The node repeats the current command while key-repeat events arrive, then sends zero velocity after a 0.65-second key-input timeout (long enough to cover common desktop keyboard repeat delay). The patrol server also has its own teleop watchdog.

Switch back to automatic mode:

```bash
ros2 service call /switch_mode patrol_interfaces/srv/SwitchMode "{keyboard_control: false}"
```

In keyboard mode, `patrol_keyboard_teleop` publishes to `/teleop/cmd_vel`. In automatic mode, those commands are ignored.

Send a patrol goal (example points are in the odom frame; adjust to the simulator's reachable area):

```bash
ros2 action send_goal /patrol patrol_interfaces/action/Patrol "{points: [{x: 1.0, y: 0.0, z: 0.0}, {x: 1.0, y: 1.0, z: 0.0}, {x: 0.0, y: 1.0, z: 0.0}]}" --feedback
```

## Safety and limitations

- The controller stops on action completion, cancellation, keyboard-mode interruption, or stale odometry.
- The velocity controller is a simple differential-drive waypoint follower; it is not Nav2.
- The lab has not been built or run against the course simulator in this environment. Confirm the simulator's odometry frame, robot namespace, and teleop topic against the original handout before claiming runtime success.
- Do not commit generated `build/`, `install/`, or `log/` directories.
