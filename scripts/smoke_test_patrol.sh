#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /tmp/ros2_course_ws/install/setup.bash
export ROS_DOMAIN_ID=43

server_log=/tmp/patrol_server_smoke.log
odom_log=/tmp/patrol_odom_smoke.log
ros2 run patrol_robot patrol_node >"$server_log" 2>&1 &
server_pid=$!
ros2 topic pub --rate 10 /odom nav_msgs/msg/Odometry \
  "{pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
  >"$odom_log" 2>&1 &
odom_pid=$!

goal_pid=""
cleanup() {
  if [ -n "$goal_pid" ]; then
    kill -TERM "$goal_pid" 2>/dev/null || true
    wait "$goal_pid" 2>/dev/null || true
  fi
  if [ -n "$odom_pid" ]; then
    kill -TERM "$odom_pid" 2>/dev/null || true
    wait "$odom_pid" 2>/dev/null || true
  fi
  kill -TERM "$server_pid" 2>/dev/null || true
  wait "$server_pid" 2>/dev/null || true
}
trap cleanup EXIT

ready=false
for _ in $(seq 1 30); do
  actions="$(ros2 action list 2>/dev/null || true)"
  services="$(ros2 service list 2>/dev/null || true)"
  if grep -Fxq "/patrol" <<<"$actions" && grep -Fxq "/switch_mode" <<<"$services"; then
    ready=true
    break
  fi
  sleep 1
done
if [ "$ready" != true ]; then
  echo "Patrol action/service did not become available."
  cat "$server_log"
  exit 1
fi

sleep 1
mode_on="$(timeout 8s ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=true 2>&1)"
grep -qi "keyboard" <<<"$mode_on"
mode_off="$(timeout 8s ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=false 2>&1)"
grep -qi "automatic" <<<"$mode_off"

goal_log=/tmp/patrol_pause_resume_smoke.log
timeout 15s ros2 run patrol_robot patrol_goal_client --ros-args \
  -p waypoints:="[1.0, 0.0]" >"$goal_log" 2>&1 &
goal_pid=$!

accepted=false
for _ in $(seq 1 30); do
  if grep -q "Patrol goal accepted" "$goal_log" 2>/dev/null; then
    accepted=true
    break
  fi
  if ! kill -0 "$goal_pid" 2>/dev/null; then
    break
  fi
  sleep 0.2
done
if [ "$accepted" != true ]; then
  echo "Patrol Action client did not get an accepted goal."
  cat "$goal_log"
  exit 1
fi

# Pause the active patrol in manual mode and move the synthetic odometry
# to the goal. The Action must not complete until automatic mode resumes.
timeout 8s ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=true
kill -TERM "$odom_pid" 2>/dev/null || true
wait "$odom_pid" 2>/dev/null || true
odom_pid=""
timeout 5s ros2 topic pub --once /odom nav_msgs/msg/Odometry \
  "{pose: {pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
sleep 0.5
if grep -qi "Patrol completed" "$goal_log"; then
  echo "Patrol Action completed while manual mode was active."
  cat "$goal_log"
  exit 1
fi

timeout 8s ros2 run patrol_robot mode_switch_client --ros-args -p keyboard_control:=false
wait "$goal_pid"
goal_pid=""
grep -qi "Reached waypoint 1" "$goal_log"
grep -qi "Patrol completed: All patrol waypoints reached" "$goal_log"

echo "Patrol smoke test passed: dedicated clients, manual pause, automatic resume and Action feedback/result."
