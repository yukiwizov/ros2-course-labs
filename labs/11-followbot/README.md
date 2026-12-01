# Lab: Visual Follow-bot

## Objective

Implement a ROS 2 node that makes a TurtleBot3 follow a bright yellow closed-loop track in Gazebo using camera feedback (textbook Chapter 12, Follow-bot).

## Known interface and behavior

- Camera input: `/camera/image_raw` (`sensor_msgs/msg/Image`)
- Velocity output: `/cmd_vel`
- Debug outputs planned:
  - `/followbot/debug/original`
  - `/followbot/debug/mask`
- Image processing: convert to HSV, threshold the yellow track, estimate its horizontal center using image moments, and calculate angular velocity from the image-center error.
- Safety: stop the robot when the line is lost, the camera stream is interrupted, or the controller shuts down; use a command watchdog.
- QoS: camera subscription should be compatible with sensor-data publishers (Best Effort where required).

## Planned package

A Python `ament_python` package named `visual_follow`, with the controller node in `follow_line.py`.

## Acceptance checks

1. The node receives camera frames.
2. Original image, binary mask, and line center/error are observable for debugging.
3. The robot follows the closed yellow loop.
4. After Gazebo Move/Rotate disturbances, the robot reacquires the line.
5. When the line is lost or camera frames stop arriving, the robot stops safely.
6. When the node exits, a zero-velocity command is sent.

## Submission

- Experiment report.
- Screenshots demonstrating the required behavior.
- All source code under the `~/lab5_ws/` workspace (excluding generated `build/`, `install/`, and `log/` artifacts where the submission instructions require a clean source tree).

## Known simulation assets

- World: `~/followbot_course/worlds/course_ros2.world`
- Model assets: `~/followbot_course/models/`
- Gazebo Classic environment variable: `GAZEBO_MODEL_PATH` should include `$HOME/followbot_course/models`.

## Verification status

Design notes are recorded; executable implementation has not yet been committed. Build, simulation, disturbance recovery, safe-stop behavior, and screenshot evidence have not been run/captured in this repository.
