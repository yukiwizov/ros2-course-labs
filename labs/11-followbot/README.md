# Lab: Visual Follow-bot

## Objective

Implement a ROS 2 node that makes a TurtleBot3 follow a bright yellow closed-loop track in Gazebo using camera feedback.

## Known interface and behavior

- Camera input: `/camera/image_raw` (`sensor_msgs/msg/Image`)
- Velocity output: `/cmd_vel`
- Debug outputs planned:
  - `/followbot/debug/original`
  - `/followbot/debug/mask`
- Image processing: convert to HSV, threshold the yellow track, estimate its horizontal center using image moments, and calculate angular velocity from the image-center error.
- Safety: stop the robot when the line is lost and when the controller shuts down; use a command watchdog.
- QoS: camera subscription should be compatible with sensor-data publishers (Best Effort where required).

## Planned package

A Python `ament_python` package named `visual_follow`, with the controller node in `follow_line.py`.

## Acceptance checks

1. The node receives camera frames.
2. Original and thresholded debug images are visible.
3. The robot follows the closed yellow loop.
4. After a Gazebo Move/Rotate disturbance, the robot reacquires the line.
5. When the line is lost, the robot stops safely.
6. When the node exits, a zero-velocity command is sent.

## Verification status

Implementation not yet committed. Build, simulation, and screenshot evidence have not been run or captured.

## Requirements still needed

Please provide the official experiment handout or full lab checklist to confirm exact submission format, parameters, screenshots, and any additional requirements.
