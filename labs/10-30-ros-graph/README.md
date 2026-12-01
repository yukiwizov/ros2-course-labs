# Lab 10/30 — Workspaces, Namespaces, Topics, and Multi-Robot Graphs

## Included runnable example

The `course_basics` package contains a small publisher/subscriber pair using `std_msgs/msg/Float32` on the relative topic `reading`. The launch file starts one pair in `/robot1` and another in `/robot2`, demonstrating how namespaces produce distinct fully qualified topic names:

- `/robot1/reading`
- `/robot2/reading`

This Float32 topic is a self-contained namespace demonstration. If the course's original `/reading` exercise specifies a different message type, retain that assignment type in the final exercise implementation.

## Build and run

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select course_basics
source install/setup.bash
ros2 launch course_basics two_robot_reading.launch.py
```

## Inspect the ROS graph

In another terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic info /robot1/reading --verbose
ros2 topic echo /robot1/reading
ros2 topic echo /robot2/reading
ros2 node info /robot1/reading_subscriber
```

## Two-robot teleoperation namespace pattern

Run a separate teleop process for each robot (each process needs its own terminal/stdin):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot1/cmd_vel
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot2/cmd_vel
```

If the robot drivers subscribe to a different fully qualified command topic, remap to that exact topic. Check with `ros2 topic info` before driving.

## QoS and remapping

Use `ros2 topic info <topic> --verbose` to inspect publisher/subscriber QoS. A subscriber must request a compatible QoS profile. Topic remapping can be applied with `--ros-args -r old_name:=new_name`; namespaces can be supplied by launch actions or `__ns` remapping.

## Deliverables and verification

Submit the required `src/` tree and experiment report. Capture the node/topic graph and demonstrate that the two namespaced streams remain separate. Build and runtime checks have not yet been run against the course Ubuntu environment.
