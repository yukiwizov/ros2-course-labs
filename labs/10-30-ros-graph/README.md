# Lab 10/30 — ROS 2 Workspaces, Packages, Namespaces and Graph

This lab implements the required package layout:

- `robot_core`: `driver`, `sensor`, and terminal `teleop` executables.
- `robot_monitor`: `monitor` executable.
- `robot_bringup`: single-robot and two-robot launch descriptions.

The earlier `course_basics` Float32 publisher/subscriber remains as a small supplementary namespace demo. The assignment implementation below uses `std_msgs/msg/String` on `/reading`.

## Build

Place the three package directories under `~/ros2_ws/src/` (or build from this repository with the same source layout):

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to robot_bringup
source install/setup.bash
```

## Single robot

```bash
ros2 launch robot_bringup single_robot.launch.py namespace:=robot_1
```

Expected graph includes:

- `/robot_1/driver`
- `/robot_1/sensor`
- `/robot_1/monitor`
- `/robot_1/cmd_vel` (`geometry_msgs/msg/Twist`)
- `/robot_1/reading` (`std_msgs/msg/String`)

## Two robots and topic isolation

```bash
ros2 launch robot_bringup two_robot.launch.py
ros2 node list
ros2 topic list
ros2 topic info /robot_1/reading --verbose
ros2 topic info /robot_2/reading --verbose
ros2 topic echo /robot_1/reading
ros2 topic echo /robot_2/reading
```

Each robot publishes a distinct String reading and has its own driver and monitor. Relative topic names resolve under the node namespace, so the two command and reading streams remain separate.

## Keyboard teleoperation and cross-namespace remapping

The `teleop` node reads WASD keys from an interactive terminal: `w/s` move forward/backward, `a/d` rotate, space stops, and `q` exits. Its default relative output is `cmd_vel`.

Control robot 1:

```bash
ros2 run robot_core teleop --ros-args -r cmd_vel:=/robot_1/cmd_vel
```

Control robot 2 from another terminal:

```bash
ros2 run robot_core teleop --ros-args -r cmd_vel:=/robot_2/cmd_vel
```

To demonstrate cross-namespace remapping explicitly, start the teleop node in one namespace but remap its output to the other robot:

```bash
ros2 run robot_core teleop --ros-args -r __ns:=/robot_1 -r /robot_1/cmd_vel:=/robot_2/cmd_vel
```

Confirm the destination with `ros2 topic info /robot_2/cmd_vel --verbose`. The driver is a command endpoint for this graph exercise: it logs received Twist commands; it does not actuate a Gazebo model by itself.

### One ground station controls both robots (assignment Part 4.2)

The original `teleop` source is unchanged. Start a small Twist fan-out node that subscribes to the ground station's single `/cmd_vel` stream and republishes each command to both robot drivers:

Terminal 1:

```bash
ros2 run robot_core teleop_fanout
```

Terminal 2:

```bash
ros2 run robot_core teleop
```

Now one keyboard input stream controls `/robot_1/cmd_vel` and `/robot_2/cmd_vel` simultaneously. The fan-out destinations can be changed without source edits:

```bash
ros2 run robot_core teleop_fanout --ros-args \
  -p input_topic:=/cmd_vel \
  -p output_topics:="['/robot_1/cmd_vel', '/robot_2/cmd_vel']"
```

The fan-out node is a command relay for the graph exercise; the `driver` nodes log commands and do not actuate Gazebo models. CI publishes one synthetic Twist input and verifies that both namespace topics receive the same linear and angular values.

## Graph inspection checklist

```bash
ros2 node list
ros2 topic list
ros2 topic info /robot_1/cmd_vel --verbose
ros2 topic info /robot_2/cmd_vel --verbose
ros2 topic echo /robot_1/reading
ros2 topic echo /robot_2/reading
ros2 node info /robot_1/monitor
rqt_graph
```

## Verification status

Source packages and launch files are committed. Run the commands in the course Ubuntu 22.04 / ROS 2 Humble environment and record actual output and screenshots in the report. No live robot actuation or Gazebo simulation is claimed by the minimal driver node.
