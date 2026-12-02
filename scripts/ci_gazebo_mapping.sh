#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
export XDG_RUNTIME_DIR=/tmp/xdg-runtime
mkdir -p "$XDG_RUNTIME_DIR" /tmp/course_evidence
chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/course_evidence
MODEL_SHARE="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
export GAZEBO_MODEL_PATH="$MODEL_SHARE/models:${GAZEBO_MODEL_PATH:-}"
colcon build --base-paths labs/11-13-teleop-wander/robot_lab --build-base /tmp/wander_build --install-base /tmp/wander_install
source /tmp/wander_install/setup.bash
export GAZEBO_MODEL_PATH="$MODEL_SHARE/models:${GAZEBO_MODEL_PATH:-}"
setsid Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
sleep 2
WORLD="$MODEL_SHARE/worlds/turtlebot3_world.world"
# Launch long-running ROS processes in their own process groups. Sending a
# signal only to "ros2 launch" can leave its Gazebo child alive indefinitely.
stop_xterm() {
  local pid="$1" pgid shell_pgid
  [[ -n "$pid" ]] || return 0
  pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d " " || true)"
  shell_pgid="$(ps -o pgid= -p "$BASHPID" 2>/dev/null | tr -d " " || true)"
  if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then
    kill -INT -- "-$pgid" 2>/dev/null || true
    sleep 1
    kill -KILL -- "-$pgid" 2>/dev/null || true
  else
    kill -INT "$pid" 2>/dev/null || true
    sleep 1
    kill -KILL "$pid" 2>/dev/null || true
  fi
}
stop_group() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in $(seq 1 30); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}

cleanup() {
  # Evidence has been flushed; terminate remaining GUI/SLAM groups without
  # waiting on launch parents, which can otherwise stall the CI container.
  local pid pgid shell_pgid
  shell_pgid="$(ps -o pgid= -p "$BASHPID" 2>/dev/null | tr -d ' ' || true)"
  for pid in "$RVIZ_PID" "$SLAM_PID" "$XVFB_PID" "$WANDER_PID" "$KEYS_PID" "$WANDER_XTERM_PID" "$KEYBOARD_XTERM_PID" "$BAG_XTERM_PID" "$BAG_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then
      kill -INT -- "-$pgid" 2>/dev/null || true
    else
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  sleep 1
  for pid in "$RVIZ_PID" "$SLAM_PID" "$XVFB_PID" "$WANDER_PID" "$KEYS_PID" "$WANDER_XTERM_PID" "$KEYBOARD_XTERM_PID" "$BAG_XTERM_PID" "$BAG_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then
      kill -KILL -- "-$pgid" 2>/dev/null || true
    else
      kill -KILL "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT

echo '[1/5] Starting headless Gazebo Classic and TurtleBot3 Waffle'
setsid ros2 launch gazebo_ros gzserver.launch.py world:="$WORLD" >"$OUT/gzserver.log" 2>&1 &
GZ_PID=$!
sleep 8
setsid ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true >"$OUT/state_publisher.log" 2>&1 &
RSP_PID=$!
sleep 3
setsid ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py x_pose:=-2.0 y_pose:=-0.5 >"$OUT/spawn.log" 2>&1 &
SPAWN_PID=$!
for attempt in $(seq 1 60); do
  scan_type="$(ros2 topic type /scan 2>/dev/null || true)"
  odom_type="$(ros2 topic type /odom 2>/dev/null || true)"
  if [[ "$scan_type" == "sensor_msgs/msg/LaserScan" && "$odom_type" == "nav_msgs/msg/Odometry" ]]; then break; fi
  sleep 1
done
if [[ "$scan_type" != "sensor_msgs/msg/LaserScan" || "$odom_type" != "nav_msgs/msg/Odometry" ]]; then
  ros2 topic list -t >"$OUT/topics_before_recording.txt" 2>&1 || true
  echo "Gazebo sensor topic types were not discovered (scan=$scan_type, odom=$odom_type)." >&2
  exit 1
fi
timeout --kill-after=5s 20s ros2 topic echo /scan sensor_msgs/msg/LaserScan --once >/dev/null
timeout --kill-after=5s 20s ros2 topic echo /odom nav_msgs/msg/Odometry --once >/dev/null

echo '[2/5] Recording real simulated sensor/TF data and moving the robot'
setsid ros2 bag record --use-sim-time --qos-profile-overrides-path labs/11-13-teleop-wander/rosbag_qos.yaml -o "$OUT/scan_demo" /scan /tf /tf_static /odom /cmd_vel >"$OUT/rosbag_record.log" 2>&1 &
BAG_PID=$!
sleep 4
setsid xterm -T "Wanderbot cmd_vel" -geometry 120x28+0+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /cmd_vel geometry_msgs/msg/Twist' >"$OUT/wander_xterm.log" 2>&1 &
WANDER_XTERM_PID=$!
sleep 2
setsid ros2 run robot_lab wander --ros-args -p use_sim_time:=true -p safe_distance:=0.5 -p linear_speed:=0.12 -p angular_speed:=0.6 -p spin_seconds:=1.0 -p forward_seconds:=5.0 >"$OUT/wander.log" 2>&1 &
WANDER_PID=$!
sleep 4.0
timeout --kill-after=5s 10s import -window root "$OUT/wander_rotate.png"
timeout --kill-after=5s 25s python3 scripts/ci_capture_wander.py "$OUT" 18
sleep 1
timeout --kill-after=5s 10s import -window root "$OUT/wander_cmd_vel.png"
stop_xterm "$WANDER_XTERM_PID"
WANDER_XTERM_PID=
stop_group "$WANDER_PID"
WANDER_PID=
setsid xterm -T "Keyboard teleop cmd_vel" -geometry 120x28+0+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /cmd_vel geometry_msgs/msg/Twist' >"$OUT/keyboard_xterm.log" 2>&1 &
KEYBOARD_XTERM_PID=$!
sleep 2
setsid ros2 run robot_lab keys_to_twist --ros-args -p use_sim_time:=true >"$OUT/keys_to_twist.log" 2>&1 &
KEYS_PID=$!
timeout --kill-after=5s 35s python3 scripts/ci_test_wander_teleop.py "$OUT"
grep -q '^result=PASS
timeout --kill-after=5s 10s import -window root "$OUT/keyboard_teleop.png"
stop_xterm "$KEYBOARD_XTERM_PID"
KEYBOARD_XTERM_PID=
stop_group "$KEYS_PID"
KEYS_PID=
python3 scripts/ci_drive_square.py
sleep 3
stop_group "$BAG_PID"
BAG_PID=
python3 scripts/validate_rosbag.py "$OUT/scan_demo"
ros2 bag info "$OUT/scan_demo" >"$OUT/rosbag_info.txt"
setsid xterm -T "rosbag info" -geometry 120x28+0+0 -e bash -lc "cat \"$OUT/rosbag_info.txt\"; sleep 10" >"$OUT/bag_info_xterm.log" 2>&1 &
BAG_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 10s import -window root "$OUT/rosbag_info.png"
stop_xterm "$BAG_XTERM_PID"
BAG_XTERM_PID=

echo '[3/5] Stopping Gazebo before deterministic bag replay'
for pid in "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do stop_group "$pid"; done
GZ_PID= RSP_PID= SPAWN_PID=
sleep 3

echo '[4/5] Replaying the bag through SLAM Toolbox using simulated time'
Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
sleep 2
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true >"$OUT/slam_toolbox.log" 2>&1 &
SLAM_PID=$!
setsid rviz2 -d labs/11-13-teleop-wander/rviz_mapping.rviz --ros-args -p use_sim_time:=true >"$OUT/rviz.log" 2>&1 &
RVIZ_PID=$!
sleep 8
timeout --kill-after=5s 180s ros2 bag play --clock=20 "$OUT/scan_demo" >"$OUT/rosbag_play.log" 2>&1
echo '[4/5] Bag replay completed; saving the latched SLAM map with Nav2 map_saver_cli'
timeout --kill-after=5s 60s ros2 run nav2_map_server map_saver_cli -f "$OUT/map"
echo '[4/5] PGM/YAML saved and validated; RViz screenshot follows'
python3 scripts/validate_nav_map.py "$OUT/map.yaml" | tee "$OUT/map_validation.txt"

echo '[5/5] Capturing a real RViz map view'
sleep 8
timeout --kill-after=5s 30s import -window root "$OUT/rviz_map.png"
timeout --kill-after=5s 15s identify "$OUT/rviz_map.png"
echo 'Gazebo mapping integration completed; artifacts are in /tmp/course_evidence.'
 "$OUT/keyboard_teleop_metrics.txt"
sleep 1
timeout --kill-after=5s 10s import -window root "$OUT/keyboard_teleop.png"
stop_xterm "$KEYBOARD_XTERM_PID"
KEYBOARD_XTERM_PID=
stop_group "$KEYS_PID"
KEYS_PID=
python3 scripts/ci_drive_square.py
sleep 3
stop_group "$BAG_PID"
BAG_PID=
python3 scripts/validate_rosbag.py "$OUT/scan_demo"
ros2 bag info "$OUT/scan_demo" >"$OUT/rosbag_info.txt"
setsid xterm -T "rosbag info" -geometry 120x28+0+0 -e bash -lc "cat \"$OUT/rosbag_info.txt\"; sleep 10" >"$OUT/bag_info_xterm.log" 2>&1 &
BAG_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 10s import -window root "$OUT/rosbag_info.png"
stop_xterm "$BAG_XTERM_PID"
BAG_XTERM_PID=

echo '[3/5] Stopping Gazebo before deterministic bag replay'
for pid in "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do stop_group "$pid"; done
GZ_PID= RSP_PID= SPAWN_PID=
sleep 3

echo '[4/5] Replaying the bag through SLAM Toolbox using simulated time'
Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
sleep 2
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true >"$OUT/slam_toolbox.log" 2>&1 &
SLAM_PID=$!
setsid rviz2 -d labs/11-13-teleop-wander/rviz_mapping.rviz --ros-args -p use_sim_time:=true >"$OUT/rviz.log" 2>&1 &
RVIZ_PID=$!
sleep 8
timeout --kill-after=5s 180s ros2 bag play --clock=20 "$OUT/scan_demo" >"$OUT/rosbag_play.log" 2>&1
echo '[4/5] Bag replay completed; saving the latched SLAM map with Nav2 map_saver_cli'
timeout --kill-after=5s 60s ros2 run nav2_map_server map_saver_cli -f "$OUT/map"
echo '[4/5] PGM/YAML saved and validated; RViz screenshot follows'
python3 scripts/validate_nav_map.py "$OUT/map.yaml" | tee "$OUT/map_validation.txt"

echo '[5/5] Capturing a real RViz map view'
sleep 8
timeout --kill-after=5s 30s import -window root "$OUT/rviz_map.png"
timeout --kill-after=5s 15s identify "$OUT/rviz_map.png"
echo 'Gazebo mapping integration completed; artifacts are in /tmp/course_evidence.'
