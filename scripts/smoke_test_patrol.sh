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

cleanup() {
  kill -TERM "$odom_pid" "$server_pid" 2>/dev/null || true
  wait "$odom_pid" "$server_pid" 2>/dev/null || true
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
mode_on="$(timeout 8s ros2 service call /switch_mode patrol_interfaces/srv/SwitchMode "{keyboard_control: true}")"
grep -qi "keyboard" <<<"$mode_on"
mode_off="$(timeout 8s ros2 service call /switch_mode patrol_interfaces/srv/SwitchMode "{keyboard_control: false}")"
grep -qi "automatic" <<<"$mode_off"

goal_result="$(timeout 20s ros2 action send_goal /patrol patrol_interfaces/action/Patrol \
  "{points: [{x: 0.0, y: 0.0, z: 0.0}]}" --feedback)"
grep -qi "All patrol waypoints reached" <<<"$goal_result"

echo "Patrol smoke test passed: service mode switch and one-waypoint Action result."
