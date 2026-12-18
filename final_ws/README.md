# Autonomous Inspection Robot — Final Project

This workspace contains the final-project implementation, separate from the earlier
11/06 point-robot patrol exercise and 11/27 visual Follow-bot experiment.

## Architecture

- `inspection_interfaces`: custom `Inspection.action`, `RobotStatus.srv`, and
  `DockStation.srv`.
- `inspection_robot/scheduler.py`: serializes requests, drives Nav2 through
  `/navigate_to_pose`, calls visual docking, then calls the station inspection
  service, publishes feedback, returns to the initial AMCL pose, and records state.
- `inspection_robot/docking.py`: detects the upright face of each yellow L-shaped floor marker from the Waffle Pi
  RGB camera with an HSV mask, image-based lateral/distance correction, an AMCL map-frame
  heading anchor, and continuous relative yaw feedback from `/odom`.
- `inspection_robot/station_task.py`: independent service that checks the
  freshness and validity of incoming LaserScan data.
- `inspection_robot/cli.py`: one CLI with `submit`, `status`, and `cancel`.

At each station, Nav2 first reaches a pre-docking pose. After the Nav2 action has
finished, the visual docking node takes exclusive control of `/cmd_vel`. It
measures normalized horizontal marker-centroid error, marker area fraction, and
marker rectangle angle, then applies low-speed proportional corrections. The
station inspection service is called only after all three errors remain inside
their tolerances for a configured number of consecutive camera frames. If docking
fails, the station inspection is skipped and the failure is recorded.

The docking controller has linear/angular speed limits, a front LaserScan safety
stop, a camera freshness timeout, an overall timeout, and a cancellation topic.
It publishes zero velocity on success, failure, timeout, and cancellation.
The scheduler rejects a second task while one is active. Navigation, docking, and
inspection failures are retried according to `recovery_attempts`; exhausted
stations are recorded and later stations are still processed.

## Interfaces

### `Inspection.action`

Goal:
- `station_names: string[]`: station labels, in execution order.
- `station_poses: geometry_msgs/PoseStamped[]`: map-frame pre-docking targets;
  array length must match `station_names` and contain at least three entries.

Result:
- `success`: true only if every docking, station check, and return navigation succeeds.
- `summary`: concise overall outcome.
- `station_results: string[]`: per-station docking, inspection, or recovery outcome.

Feedback:
- `state`: current scheduler state (including `DOCKING`).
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

### `DockStation.srv`

Request:
- `station_name`: name of the station whose yellow marker is being approached.
- `target_yaw`: target map-frame heading copied from the station's NavigateToPose goal.

Response:
- `success`: true only after stable visual convergence.
- `lateral_error`: normalized horizontal marker-centroid error.
- `area_error`: target marker-area fraction minus measured fraction.
- `angle_error_deg`: signed map-frame heading error (target yaw minus current AMCL yaw).
- `iterations`: number of visual correction frames.
- `message`: convergence, timeout, cancellation, or safety-stop explanation.

## State machine

- `IDLE -> NAVIGATING`: a valid action goal is accepted and the first station is selected.
- `NAVIGATING -> DOCKING`: Nav2 reports that the pre-docking goal succeeded.
- `DOCKING -> INSPECTING`: marker is detected and all visual errors remain in tolerance for the stable-frame count.
- `DOCKING -> RECOVERING`: marker loss, stale camera, close obstacle, or docking timeout.
- `NAVIGATING -> RECOVERING`: Nav2 is unavailable, rejects the goal, times out, or reports failure.
- `INSPECTING -> RECOVERING`: station service is unavailable, stale sensor data is received, or the check fails.
- `RECOVERING -> NAVIGATING/DOCKING/INSPECTING`: a configured retry is attempted.
- `RECOVERING -> NAVIGATING` (next station): retries are exhausted; the station is recorded as skipped.
- `INSPECTING -> NAVIGATING`: inspection finishes and the next station is selected.
- `NAVIGATING/DOCKING/INSPECTING/RECOVERING -> RETURNING`: all requested stations have been processed.
- `RETURNING -> IDLE`: the initial AMCL pose is reached, or the task terminates with a recorded return failure.
- `any active state -> IDLE`: client cancellation is accepted, Nav2 is canceled if active, and visual docking receives a stop request.

Every transition is emitted as a `[STATE]` log record. The docking node emits
`[DOCK_ERROR]` for successive error measurements and `[DOCK] success` only after
stable convergence. A second goal received while active is rejected.

## Build

Requires Ubuntu 22.04, ROS 2 Humble, Nav2, Gazebo Classic, TurtleBot3 Waffle Pi
simulation, `cv_bridge`, OpenCV, and the course map:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-msgs \
  ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-navigation2 \
  ros-humble-sensor-msgs ros-humble-std-srvs ros-humble-cv-bridge
REPO_ROOT="$PWD"
if [[ -d "$REPO_ROOT/final_ws/src" ]]; then
  SOURCE_ROOT="$REPO_ROOT/final_ws"  # cloned repository
else
  SOURCE_ROOT="$REPO_ROOT"           # extracted submission archive
fi
mkdir -p ~/final_ws/{src,maps,worlds}
cp -a "$SOURCE_ROOT/src/." ~/final_ws/src/
cp -a "$SOURCE_ROOT/maps/." ~/final_ws/maps/
cp -a "$SOURCE_ROOT/worlds/." ~/final_ws/worlds/
cd ~/final_ws
base64 -d maps/course_map.pgm.gz.b64 | gzip -dc > maps/map.pgm
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

The supplied world file reuses the stock `turtlebot3_world` model and adds three
collision-free yellow L-shaped station markers. Each marker has a yellow square on
the floor joined to an upright visual face; the stock walls and floor layout are not edited.
The Waffle Pi model is used because this variant supplies the RGB camera needed
for visual docking.

Terminal 1 — Gazebo server with the project world:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export GAZEBO_MODEL_PATH="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo/models:${GAZEBO_MODEL_PATH:-}"
ros2 launch gazebo_ros gzserver.launch.py world:=$PWD/final_ws/worlds/turtlebot3_docking.world
```

Terminal 2 — Gazebo GUI:

```bash
source /opt/ros/humble/setup.bash
ros2 launch gazebo_ros gzclient.launch.py
```

Terminal 3 — robot state publisher:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true
```

Terminal 4 — spawn the Waffle Pi model (run after the Gazebo `/spawn_entity`
service is available):

```bash
source /opt/ros/humble/setup.bash
MODEL_SHARE="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
ros2 run gazebo_ros spawn_entity.py -entity waffle_pi \
  -file "$MODEL_SHARE/models/turtlebot3_waffle_pi/model.sdf" \
  -x -2.0 -y -0.5 -z 0.01
```

Verify the two sensor streams:

```bash
ros2 topic type /scan
ros2 topic type /camera/image_raw
ros2 topic hz /camera/image_raw
```

Terminal 5 — Nav2 using the course map and tighter pre-docking goal tolerances:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
REPO_ROOT="$PWD"  # Run from the repository root or extracted submission-package root.
NAV2_PARAMS="$(ros2 pkg prefix turtlebot3_navigation2)/share/turtlebot3_navigation2/param/humble/waffle_pi.yaml"
/usr/bin/python3 "$REPO_ROOT/scripts/prepare_nav2_docking_params.py" \
  --input "$NAV2_PARAMS" --output /tmp/waffle_pi_docking.yaml \
  --xy-goal-tolerance 0.05 --yaw-goal-tolerance 0.05
ros2 launch turtlebot3_navigation2 navigation2.launch.py \
  use_sim_time:=true map:=$HOME/final_ws/maps/course_map.yaml \
  params_file:=/tmp/waffle_pi_docking.yaml
```

Set the robot's initial pose in RViz with **2D Pose Estimate**. Wait for AMCL and
Nav2 lifecycle nodes to become active.

Terminal 6 — inspection scheduler, visual docking and station task:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
ros2 launch inspection_robot inspection.launch.py
```

Terminal 7 — query status and check that docking service is available:

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
ros2 run inspection_robot inspection_cli status query
ros2 service list | grep '/inspection/dock'
```

The marker centers in `worlds/turtlebot3_docking.world` are Gazebo-world
coordinates: A=(-1.50,-0.85), B=(-1.50,0.15), C=(-1.50,1.15). The sample
pre-docking goals below assume the map frame is aligned with Gazebo world and the
robot approaches each marker along +Y. If the course map has a non-identity
map-to-world transform, calibrate marker positions and map-frame goals before
running. Do not treat these example coordinates as proven reachable on an
uninspected course map.

Submit at least three map-frame pre-docking poses (the supplied example is 0.65 m
before each marker, facing it):

```bash
ros2 run inspection_robot inspection_cli submit \
  --stations "A:-1.5,-1.5,1.5707963;B:-1.5,-0.5,1.5707963;C:-1.5,0.5,1.5707963" \
  --ros-args -p use_sim_time:=true
```

Other client commands:

```bash
ros2 run inspection_robot inspection_cli status disable
ros2 run inspection_robot inspection_cli status enable
ros2 run inspection_robot inspection_cli cancel
```

## Docking parameters

The docking node exposes `target_area_fraction`, `area_tolerance`,
`lateral_tolerance`, `angle_tolerance_deg`, `stable_frames`, `max_duration`,
`camera_timeout`, `kp_lateral`, `kp_angle`, `kp_area`, and linear/angular
speed limits. The defaults are conservative starting values, not calibrated
measurements; tune them against the actual camera image and marker scale. Save
the `[DOCK_ERROR]` log sequence and compare the robot's final AMCL pose across
repeated docking trials and after manually moving the robot away from the marker.

## Repeatability and displacement recovery test

After the three-station scheduler task has returned and the scheduler is idle,
run the standalone evaluator. It sends Nav2 goals to the same pre-docking pose
three times, calls the same `/inspection/dock` service, records AMCL poses, and
saves camera frames immediately before and after each docking. It then applies a
short, low-speed rotate-and-creep disturbance through `/cmd_vel`, navigates back
to the same pre-docking pose, docks again, and records the recovery result.

```bash
source /opt/ros/humble/setup.bash
source ~/final_ws/install/setup.bash
/usr/bin/python3 scripts/evaluate_docking_repeatability.py \
  --station B --x -1.5 --y -0.5 --yaw 1.5707963 \
  --staging-x -1.5 --staging-y -1.5 --staging-yaw 1.5707963 \
  --restore-x -2.0 --restore-y -0.5 --restore-yaw 0.0 \
  --trials 3 --output-dir /tmp/docking_repeatability
```

The evaluator writes `docking_repeatability.csv`, a metrics text file, and
before/after camera PNGs. The default acceptance limits are 0.15 m maximum
pairwise position spread and 10 degrees maximum yaw spread; the perturbed
recovery pose is compared with the mean of the repeated trials. These are
project-selected evaluation thresholds, not values supplied by the handout.
The disturbance is a deterministic simulated motion command, not a claim of
manual GUI dragging. For a manual check, move the robot with TurtleBot3 teleop,
then rerun the evaluator from the same pre-docking pose.

## Important verification boundary

The repository has an automated Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic /
Nav2 verification record. The final revision passed the three-station inspection,
visual docking, return-to-start, repeatability and perturbation-recovery checks in
GitHub Actions run 50307849314; the independent ROS 2 build and static-check
workflows also passed (runs 50307849408 and 50307849350). These are containerized
simulation results, not tests on a physical TurtleBot3. The map metadata and PGM
structure are checked automatically, but visual map quality still needs a manual
RViz review. For a local reproduction, calibrate the map-to-world transform and
capture fresh logs/screenshots in the target desktop ROS 2 environment.
