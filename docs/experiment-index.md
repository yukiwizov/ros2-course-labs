# Experiment Index

This index records the ROS 2 Humble course sequence already supplied by the user. Implementation status is kept separate from build, simulation, and evidence status.

## Environment and submission conventions

- Target OS: Ubuntu 22.04 (Jammy), amd64/arm64, UTF-8, at least 15 GB available.
- ROS 2 distribution: Humble (`ROS_DISTRO=humble`).
- Use the Tsinghua domestic mirrors for Ubuntu, ROS 2, and rosdep where required by the course setup.
- TurtleBot3 model: Waffle.
- Workspaces referenced in the course: `~/ros2_ws`, `~/lab3_ws`, `~/lab4_ws`, `~/lab5_ws`, and `~/final_ws`.
- Before submission, remove generated workspace artifacts such as `build/`, `install/`, and `log/`; submit source code rather than machine-specific build output.
- Keep each experiment's report, source, run instructions, checks, and evidence together.

## Course sequence

| Date | Topic | Confirmed requirements | Verification / deliverables | Status |
|---|---|---|---|---|
| Environment setup | Ubuntu 22.04 + ROS 2 Humble | Configure the supported OS/architecture, UTF-8 environment, ROS 2 Humble, package sources/mirrors, and rosdep. | Record environment details and ensure the ROS 2 CLI/toolchain is usable. | Setup guide and environment diagnostic committed |
| 10/30 | Workspaces, packages, namespaces, and ROS graph | Required packages: `robot_core` (executables `driver`, `sensor`, `teleop`), `robot_monitor` (executable `monitor`), and `robot_bringup`. Use `/cmd_vel`, `/reading`, `std_msgs/msg/String`, namespaces `/robot_1` and `/robot_2`; test single/two-robot graphs, cross-namespace teleop remapping, and simultaneous control of both robots from one unchanged ground-station node. | Inspect node/topic lists, `ros2 topic echo/info`, QoS and rqt_graph. Submit source under `~/ros2_ws/src` (excluding build/install/log) and Markdown/PDF report with graph and teleop screenshots. | All source packages build; CI verifies two-robot graph/String messages, robot-1-only teleop, cross-namespace remapping, and one-input-to-two-output `teleop_fanout`. Live DDS endpoint graph, one-to-two teleop fanout and PTY keyboard evidence captured in [workflow artifact](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46863596299); driver remains a graph/command receiver rather than a Gazebo base controller |
| 11/6 | Patrol robot: services and actions | Define `Patrol.action`: a `geometry_msgs/Point[]` goal, feedback reporting the point reached, and a success result. Define `SwitchMode.srv`: request `bool keyboard_control`, response `string message`. Provide Action and Service clients, 2-D point-robot constant-speed motion with no angular velocity, pause/resume between automatic and manual modes, and 1 Hz position/mode/total-distance status. | Verify service/action interfaces, mode switching, teleoperation, patrol feedback/result, and the 1 Hz pose/mode status. | Dedicated Action/Service clients, planar velocity, odometry-distance, PTY planar keyboard, and synthetic-odometry Action pause/resume integration tests pass in CI. 2-D point-robot simulator, Action/Service clients, PTY manual takeover, 0.127 m manual displacement and automatic resume captured in [workflow artifact](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46862646449); actual Gazebo/physical robot is not part of this point-robot model |
| 11/13 | Keyboard teleop, Wanderbot and offline mapping | Complete `keys_to_twist.py` key coefficients and acceleration ramp; compute the minimum valid LaserScan range in the forward sector; implement forward/rotate state transitions; record `/scan`, `/tf`, `/tf_static`, `/odom` to rosbag; replay through SLAM Toolbox and save `map.pgm` + `map.yaml`. | Verify keyboard movement and speed ramp, obstacle avoidance, rosbag contents, SLAM replay, map interpretation questions, and attach actual map artifacts. | Package, run guide, report and rosbag simulated-time/QoS configuration committed. Headless Gazebo Classic successfully spawned Waffle, drove it and recorded a real simulated bag (6,984 messages over 72.9 s across /scan, /odom, /tf, /tf_static and /cmd_vel); metadata preflight passed. SLAM Toolbox replay generated a valid 88×102 PGM at 0.05 m/cell and an RViz screenshot. See [latest mapping workflow evidence](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46872387410). |
| 11/20 | Nav2 map-based autonomous navigation | TurtleBot3 Waffle; Gazebo `turtlebot3_world.launch.py`; map files `~/lab3_ws/map.pgm` and `~/lab3_ws/map.yaml` (YAML image field points to the PGM); Nav2 launch with `use_sim_time:=true`. Implement `robot_nav/nav_goals` with `build_goal(x,y,yaw)`, feedback and result callbacks, and configurable cyclic waypoint patrol (the final successful waypoint wraps to the first). | Verify RViz 2D Pose Estimate/Nav2 Goal; `/navigate_to_pose`, `/goal_pose`, `/initialpose`, global/local costmaps, `/plan`, `/local_plan`; run waypoint client and capture results. | Source packages build; Nav2 Gazebo integration loaded the generated map, activated Nav2, set AMCL initial pose, reached a NavigateToPose goal (SUCCEEDED, 13.57 s, 7 feedback messages), and exercised the submitted two-waypoint client through cyclic wrap. Evidence: [latest Nav2 workflow](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46873202543), with map/goal/path and terminal evidence; the input map's RViz source view is preserved from the 11/13 mapping artifact. Manual Nav2 GUI clicks are not claimed. NavigateToPose SUCCEEDED in 13.57 s with 7 feedback messages, and the two-waypoint client completed three full cycles. |
| 11/27 | Follow-bot visual line following (textbook Chapter 12) | Use camera images to detect a bright yellow closed-loop track, estimate line-center error, and control TurtleBot3 motion. Publish annotated original and threshold/debug images; recover after Gazebo Move/Rotate disturbances; stop safely on line loss, camera interruption, or node exit. | Verify camera input, image segmentation/center visualization, closed-loop tracking, disturbance recovery, and safe-stop behavior. Submit report, screenshots proving operation, and all code under `~/lab5_ws/`. | Source package builds; synthetic-image CI verifies both steering directions, original/mask debug images, line-loss stop, and camera timeout watchdog. Gazebo Classic integration on the supplied course world captured 938 camera frames, 1,323 odometry samples and 5.161 m path length. A programmatic Gazebo /set_entity_state disturbance (0.18 m lateral + 0.15 rad yaw) was followed by 186/186 valid mask frames and 1.322 m of continued tracking. This is not a manual GUI Move/Rotate demonstration. See [Follow-bot Gazebo evidence](https://github.com/yukiwizov/ros2-course-labs/actions/runs/46901596335). |
| Final project | Callable autonomous inspection robot | One custom `.srv` and one `.action`; CLI submit/status/cancel; serialized scheduler with state logging, Nav2 `navigate_to_pose`, independent station inspection, at least three stations, feedback/result, cancellation, concurrency rejection, exception recovery and return to initial pose. | Submit complete `~/final_ws/src`, interface definitions, state transition logs, three-station Gazebo/Nav2 screenshots, cancellation/concurrency/recovery evidence, and start instructions. Choose one 15% optional item (precision docking or RL LaserScan obstacle avoidance). | New `final_ws` source packages, unified CLI, scheduler, LaserScan station task node, Chinese report template and build/Gazebo integration workflows committed on `final-project`. Build and real three-station runtime results are pending workflow execution; optional 15% item is not yet implemented. See [final-project source](../final_ws/README.md) and [submission guide](final-project-submission.md). |

## Known Follow-bot interface notes

- Camera input: `/camera/image_raw` (`sensor_msgs/msg/Image`).
- Velocity output: `/cmd_vel`.
- Debug topics: `/followbot/debug/original` and `/followbot/debug/mask`.
- Implementation: ROS 2 Python `ament_python` package `visual_follow`; HSV yellow thresholding, image-moment centroid, proportional steering control, sensor-data-compatible image QoS, and a command watchdog.
- Gazebo Classic course world: `~/followbot_course/worlds/course_ros2.world`; model assets under `~/followbot_course/models`.
- If camera frame rate is below 5 Hz, inspect the TurtleBot3 Waffle camera SDF update rate and image dimensions as prescribed in the handout.

## Verification status definitions

- **Demo/source committed**: source files exist, but full assignment coverage is not implied.
- **Build passed**: the stated build/check was actually run successfully.
- **Simulation passed**: the required simulation behavior was actually observed.
- **Evidence captured**: required screenshots/logs were actually captured.

GitHub Actions validate Python/XML/shell metadata, build the ROS 2 Humble source workspace, and run headless tests. These do not substitute for Gazebo/RViz simulation, map-based Nav2 navigation, manual operation on the user's course machine/robot, or screenshot evidence.


## Submission packaging

Use `scripts/package_submission.py` to assemble one clean ZIP per experiment. The tool selects the correct ROS packages and Chinese report, excludes generated `build/`, `install/`, and `log/`, and can attach complete workspace source trees, actual maps, bag files, and per-lab screenshot folders. Use `--strict` for final packaging; it requires the map for 11/13 and 11/20 and the minimum screenshot count listed in the original handouts. It never fabricates missing evidence.
