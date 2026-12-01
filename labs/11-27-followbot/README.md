# Lab 11/27 — Follow-bot Visual Line Following

## Implementation

The `visual_follow` ROS 2 Python package subscribes to `/camera/image_raw`, thresholds the bright yellow track in HSV, computes the mask centroid, and publishes differential-drive commands to `/cmd_vel`.

Debug image topics:

- `/followbot/debug/original`: camera image with image center, detected line center, and normalized error overlaid.
- `/followbot/debug/mask`: binary yellow-track mask.

The image subscription uses the ROS sensor-data QoS profile. The controller stops when the line is not detected, before the first image, or when image frames time out. It also publishes zero velocity during normal shutdown.

## Build

Copy the `visual_follow` package into the source directory of `~/lab5_ws`, then:

```bash
source /opt/ros/humble/setup.bash
cd ~/lab5_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select visual_follow
source install/setup.bash
```

Required Ubuntu/ROS packages include:

```bash
sudo apt update
sudo apt install -y ros-humble-cv-bridge python3-opencv ros-humble-rqt-image-view
```

## Run

Use the course-provided Gazebo assets at `~/followbot_course/worlds/course_ros2.world` and `~/followbot_course/models/followbot_course/`. These world/model assets are external course resources and are not fabricated or duplicated in this repository. Start the course world and spawn the TurtleBot3 Waffle using the handout's launch sequence. Ensure `GAZEBO_MODEL_PATH` includes the course model directory, for example:

```bash
export GAZEBO_MODEL_PATH=$HOME/followbot_course/models:$GAZEBO_MODEL_PATH
```

Then launch the controller:

```bash
ros2 launch visual_follow follow_line.launch.py
```

Inspect images:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/followbot/debug/original` and `/followbot/debug/mask` in the image viewer.

## Tuning

The HSV bounds, ROI, minimum mask area, linear speed, angular gain, and image timeout are ROS parameters. Start with conservative speed and adjust HSV bounds for the lighting/material in the supplied world. Confirm the sign of angular correction in simulation before increasing speed.

If camera throughput is below the lab's required rate, inspect the Waffle camera SDF update rate and resolution as specified in the handout. Previously noted tuning values were update rate 10 Hz and image size 320x240, instead of 30 Hz and 1920x1080.

## Acceptance checklist

- [ ] Camera frames arrive on `/camera/image_raw`.
- [ ] Debug original and binary mask images are visible.
- [ ] The detected center follows the yellow track.
- [ ] The robot completes the closed loop.
- [ ] After Gazebo Move/Rotate disturbances, it reacquires the track.
- [ ] It stops on line loss and camera timeout.
- [ ] It sends zero velocity on shutdown.
- [ ] Capture the screenshots required by the report.

## Verification status

Source package build and the CI synthetic-image smoke test passed. The test verifies right-of-center yellow-line steering and zero velocity on line loss. The course Gazebo world/model, Waffle camera stream, closed-loop tracking, Move/Rotate disturbance recovery, and screenshots still require verification in the target Ubuntu environment.
