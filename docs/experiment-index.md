# Experiment Index

This index records the ROS 2 Humble course sequence already supplied by the user. It is not a request for the handouts to be re-uploaded. Implementation status is kept separate from build, simulation, and evidence status.

## Environment and submission conventions

- Target OS: Ubuntu 22.04 (Jammy), amd64/arm64, UTF-8, at least 15 GB available.
- ROS 2 distribution: Humble (`ROS_DISTRO=humble`).
- Use the Tsinghua domestic mirrors for Ubuntu, ROS 2, and rosdep where required by the course setup.
- TurtleBot3 model: Waffle.
- Workspaces referenced in the course: `~/ros2_ws`, `~/lab4_ws`, and `~/lab5_ws`.
- Before submission, remove generated workspace artifacts such as `build/`, `install/`, and `log/`; submit source code rather than machine-specific build output.
- Keep each experiment's report, source, run instructions, checks, and evidence together.

## Course sequence

| Date | Topic | Confirmed requirements | Verification / deliverables | Status |
|---|---|---|---|---|
| Environment setup | Ubuntu 22.04 + ROS 2 Humble | Configure the supported OS/architecture, UTF-8 environment, ROS 2 Humble, package sources/mirrors, and rosdep. | Record environment details and ensure the ROS 2 CLI/toolchain is usable. | Setup guide and environment diagnostic committed |
| 10/30 | Workspaces, packages, namespaces, and ROS graph | Create workspaces and packages; configure Python package entry points; understand node names, namespaces and fully qualified names (FQNs); implement topic publishers/subscribers; exercise one-robot and two-robot teleoperation/monitoring; use `/cmd_vel`, `/reading`, and namespace/topic remapping. | Inspect node/topic lists; use `ros2 topic echo`, `ros2 topic info`, QoS inspection, and graph tools. Submit `src/` and the experiment report. | Namespace-aware publisher/subscriber demo and two-namespace launch committed; teleop commands documented |
| 11/6 | Patrol robot: services and actions | Define `Patrol.action`: a `geometry_msgs/Point[]` goal, feedback reporting the point reached, and a success result. Define `SwitchMode.srv`: request `bool keyboard_control`, response `string message`. Support automatic patrol and switching to/from keyboard teleoperation; publish pose and current mode at 1 Hz. | Verify service/action interfaces, mode switching, teleoperation, patrol feedback/result, and the 1 Hz pose/mode status. | Interfaces and waypoint patrol controller committed; odometry and teleop watchdog stops included |
| 11/20 | Nav2 map-based autonomous navigation | Build/use a map and configure Nav2 for TurtleBot3 Waffle autonomous navigation. The wrapper uses the official TurtleBot3 Navigation2 launch file; map and any custom parameters remain course-specific. | Verify localization, Nav2 lifecycle/bringup, goal execution and navigation behavior in the required simulation. Submit the source/configuration and report/evidence specified by the assignment. | Configurable Nav2 launch wrapper committed; map and simulation not yet verified |
| 11/27 | Follow-bot visual line following (textbook Chapter 12) | Use camera images to detect a bright yellow closed-loop track, estimate line-center error, and control TurtleBot3 motion. Publish annotated original and threshold/debug images; recover after Gazebo Move/Rotate disturbances; stop safely on line loss, camera interruption, or node exit. | Verify camera input, image segmentation/center visualization, closed-loop tracking, disturbance recovery, and safe-stop behavior. Submit report, screenshots proving operation, and all code under `~/lab5_ws/`. | HSV follower, debug image publishers, launch file, and safe-stop watchdog committed |

## Known Follow-bot interface notes

- Camera input: `/camera/image_raw` (`sensor_msgs/msg/Image`).
- Velocity output: `/cmd_vel`.
- Debug topics: `/followbot/debug/original` and `/followbot/debug/mask`.
- Implementation: ROS 2 Python `ament_python` package `visual_follow`; HSV yellow thresholding, image-moment centroid, proportional steering control, sensor-data-compatible image QoS, and a command watchdog.
- Gazebo Classic course world was previously identified at `~/followbot_course/worlds/course_ros2.world`; model assets under `~/followbot_course/models`.
- Camera performance tuning noted in the prior discussion: if the frame rate is below 5 Hz, inspect the TurtleBot3 Waffle camera SDF settings (update rate, image width and height) as prescribed in the lab instructions.

## Verification status definitions

- **Demo/source committed**: source files exist, but full assignment coverage is not implied.
- **Build passed**: the stated build/check was actually run successfully.
- **Simulation passed**: the required simulation behavior was actually observed.
- **Evidence captured**: required screenshots/logs were actually captured.

GitHub Actions workflows have been added for Python/XML static checks and an Ubuntu 22.04 / ROS 2 Humble colcon build. Their results must be checked before marking CI as passed. No simulation result or screenshot is claimed unless it has actually been produced.
