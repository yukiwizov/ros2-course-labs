#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /tmp/nav2_install/setup.bash
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
export XDG_RUNTIME_DIR=/tmp/nav2-runtime
mkdir -p "$XDG_RUNTIME_DIR" /tmp/nav2_evidence
chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/nav2_evidence
MAP_FILE=/tmp/mapping_artifacts/map.yaml
test -f "$MAP_FILE"
test -f /tmp/mapping_artifacts/map.pgm
cp /tmp/mapping_artifacts/map.pgm "$OUT/map.pgm"
cp "$MAP_FILE" "$OUT/map.yaml"
python3 scripts/validate_nav_map.py "$MAP_FILE" >"$OUT/map_validation.txt"
MODEL_SHARE="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
export GAZEBO_MODEL_PATH="$MODEL_SHARE/models:${GAZEBO_MODEL_PATH:-}"
setsid Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
setsid ros2 launch gazebo_ros gzserver.launch.py world:="$MODEL_SHARE/worlds/turtlebot3_world.world" >"$OUT/gzserver.log" 2>&1 &
GZ_PID=$!
for attempt in $(seq 1 45); do
  if ros2 service list 2>/dev/null | grep -qx '/spawn_entity'; then break; fi
  sleep 1
done
if ! ros2 service list 2>/dev/null | grep -qx '/spawn_entity'; then
  ros2 service list >"$OUT/gazebo_services.txt" 2>&1 || true
  echo 'Gazebo factory /spawn_entity service unavailable' >&2
  exit 1
fi
setsid ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true >"$OUT/state_publisher.log" 2>&1 &
RSP_PID=$!
sleep 3
setsid ros2 run gazebo_ros spawn_entity.py -entity waffle -file "$MODEL_SHARE/models/turtlebot3_waffle/model.sdf" -x -2.0 -y -0.5 -z 0.01 >"$OUT/spawn.log" 2>&1 &
SPAWN_PID=$!
for attempt in $(seq 1 45); do
  if ros2 topic type /scan 2>/dev/null | grep -qx 'sensor_msgs/msg/LaserScan'; then break; fi
  sleep 1
done
timeout --kill-after=5s 20s ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --qos-reliability best_effort >/dev/null

echo '[1/3] Starting course Nav2 launch with the real SLAM map'
setsid ros2 launch course_nav2 navigation.launch.py map:="$MAP_FILE" use_sim_time:=true >"$OUT/nav2_launch.log" 2>&1 &
NAV2_PID=$!
sleep 15
ros2 action list >"$OUT/nav2_actions.txt" 2>&1 || true
ros2 lifecycle nodes >"$OUT/nav2_lifecycle_nodes.txt" 2>&1 || true
ros2 topic list -t >"$OUT/nav2_topics.txt" 2>&1 || true

echo '[2/3] Setting AMCL initial pose and sending a real navigation goal'
timeout --kill-after=10s 240s python3 scripts/ci_nav2_goal.py --ros-args -p use_sim_time:=true >"$OUT/nav2_goal.log" 2>&1
echo '[3/4] Exercising the submitted robot_nav waypoint client'
set +e
timeout --signal=INT --kill-after=5s 90s ros2 run robot_nav nav_goals --ros-args -p use_sim_time:=true -p max_cycles:=3 -p waypoints:="[-1.5,-0.5,0.0,-1.0,-0.5,0.0]" >"$OUT/robot_nav_waypoints.log" 2>&1
waypoint_status=$?
set -e
if [[ "$waypoint_status" -ne 0 && "$waypoint_status" -ne 124 && "$waypoint_status" -ne 130 ]]; then
  echo "robot_nav waypoint client exited unexpectedly: $waypoint_status" >&2
  exit "$waypoint_status"
fi
reached_count="$(grep -c 'Waypoint reached successfully' "$OUT/robot_nav_waypoints.log" || true)"
if [[ "$reached_count" -lt 3 ]]; then
  echo "Expected at least three successful waypoint arrivals to prove cyclic wrap; got $reached_count." >&2
  exit 1
fi
echo "Cyclic waypoint integration: $reached_count successful arrivals."
setsid xterm -T "Nav2 navigation result" -geometry 120x30+0+0 -e bash -lc "cat '$OUT/nav2_metrics.txt'; echo; tail -n 12 '$OUT/robot_nav_waypoints.log'; sleep 10" >"$OUT/nav2_xterm.log" 2>&1 &
XTERM_PID=$!
sleep 2
timeout --kill-after=5s 10s import -window root "$OUT/nav2_goal_terminal.png"
kill -INT -- "-$XTERM_PID" 2>/dev/null || true
sleep 1
kill -KILL -- "-$XTERM_PID" 2>/dev/null || true
sleep 5

echo '[4/4] Capturing the live Nav2 action-server list'
setsid xterm -T "Nav2 action servers" -geometry 100x28+0+0 -e bash -lc "cat '$OUT/nav2_actions.txt'; sleep 10" >"$OUT/nav2_actions_xterm.log" 2>&1 &
ACTIONS_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 10s import -window root "$OUT/nav2_actions.png"
kill -INT -- "-$ACTIONS_XTERM_PID" 2>/dev/null || true
sleep 1
kill -KILL -- "-$ACTIONS_XTERM_PID" 2>/dev/null || true
identify "$OUT/nav2_actions.png"
sleep 5
xwininfo -root -tree >"$OUT/x_windows.txt"
RVIZ_WINDOW_ID="$(awk 'tolower($0) ~ /rviz2/ {print $1; exit}' "$OUT/x_windows.txt")"
if [[ -z "$RVIZ_WINDOW_ID" ]]; then
  echo 'RViz window was not found in the X11 window tree' >&2
  cat "$OUT/x_windows.txt" >&2
  exit 1
fi
xdotool windowmove "$RVIZ_WINDOW_ID" 0 0
xdotool windowsize "$RVIZ_WINDOW_ID" 1280 800
xdotool windowmap "$RVIZ_WINDOW_ID"
xdotool windowraise "$RVIZ_WINDOW_ID"
sleep 5
timeout --kill-after=5s 15s import -window "$RVIZ_WINDOW_ID" "$OUT/nav2_rviz.png"
identify "$OUT/nav2_rviz.png"

echo 'Nav2 localization, RViz visualization and navigate_to_pose integration completed.'
