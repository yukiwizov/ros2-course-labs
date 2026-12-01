#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /tmp/ros2_course_ws/install/setup.bash
export ROS_DOMAIN_ID=42

log_file=/tmp/ros2_graph_smoke.log
ros2 launch robot_bringup two_robot.launch.py >"$log_file" 2>&1 &
launch_pid=$!
cleanup() {
  kill -TERM "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT

nodes=""
required_nodes=(
  /robot_1/driver /robot_1/sensor /robot_1/monitor
  /robot_2/driver /robot_2/sensor /robot_2/monitor
)
all_nodes_ready=false
for _ in $(seq 1 30); do
  nodes="$(timeout 5s ros2 node list 2>/dev/null || true)"
  all_nodes_ready=true
  for node in "${required_nodes[@]}"; do
    if ! grep -Fxq "$node" <<<"$nodes"; then
      all_nodes_ready=false
      break
    fi
  done
  if [ "$all_nodes_ready" = true ]; then
    break
  fi
  sleep 1
done

if [ "$all_nodes_ready" != true ]; then
  echo "One or more expected ROS nodes did not become visible:"
  printf '%s\n' "$nodes"
  cat "$log_file"
  exit 1
fi

topics="$(timeout 5s ros2 topic list)"
for topic in /robot_1/cmd_vel /robot_2/cmd_vel /robot_1/reading /robot_2/reading; do
  if ! grep -Fxq "$topic" <<<"$topics"; then
    echo "Missing ROS topic: $topic"
    cat "$log_file"
    exit 1
  fi
done

reading1="$(timeout 8s ros2 topic echo --once /robot_1/reading)"
reading2="$(timeout 8s ros2 topic echo --once /robot_2/reading)"
grep -q "robot_1 sensor online" <<<"$reading1"
grep -q "robot_2 sensor online" <<<"$reading2"

echo "ROS graph smoke test passed: two namespaces, six nodes, four topics, String messages."
