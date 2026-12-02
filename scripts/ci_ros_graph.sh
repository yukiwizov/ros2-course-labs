#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /tmp/graph_install/setup.bash
export XDG_RUNTIME_DIR=/tmp/graph-runtime
mkdir -p "$XDG_RUNTIME_DIR" /tmp/graph_evidence
chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/graph_evidence
setsid Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
setsid ros2 launch robot_bringup two_robot.launch.py >"$OUT/two_robot_launch.log" 2>&1 &
LAUNCH_PID=$!
for attempt in $(seq 1 45); do
  if ros2 topic list 2>/dev/null | grep -qx '/robot_1/reading' && ros2 topic list 2>/dev/null | grep -qx '/robot_2/reading'; then break; fi
  sleep 1
done
timeout --kill-after=5s 15s ros2 topic echo /robot_1/reading std_msgs/msg/String --once >/dev/null
timeout --kill-after=5s 15s ros2 topic echo /robot_2/reading std_msgs/msg/String --once >/dev/null
ros2 topic list -t >"$OUT/ros_topics.txt"
setsid ros2 run robot_core teleop_fanout >"$OUT/teleop_fanout.log" 2>&1 &
FANOUT_PID=$!
sleep 4
ros2 node list >"$OUT/ros_nodes.txt"
ros2 topic info /robot_1/cmd_vel --verbose >"$OUT/robot_1_cmd_vel_info.txt"
ros2 topic info /robot_2/cmd_vel --verbose >"$OUT/robot_2_cmd_vel_info.txt"
python3 scripts/ci_render_ros_graph.py "$OUT/ros_graph.png"
setsid xterm -T "ROS graph nodes and topics" -geometry 120x30+0+0 -e bash -lc "ros2 node list; echo; ros2 topic list; sleep 10" >"$OUT/graph_xterm.log" 2>&1 &
GRAPH_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 10s import -window root "$OUT/ros_graph_terminal.png"
kill -INT -- "-$GRAPH_XTERM_PID" 2>/dev/null || true
sleep 1
kill -KILL -- "-$GRAPH_XTERM_PID" 2>/dev/null || true
setsid xterm -T "robot_1 cmd_vel" -geometry 80x25+0+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /robot_1/cmd_vel geometry_msgs/msg/Twist' >"$OUT/robot_1_xterm.log" 2>&1 &
ROBOT1_XTERM_PID=$!
setsid xterm -T "robot_2 cmd_vel" -geometry 80x25+640+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /robot_2/cmd_vel geometry_msgs/msg/Twist' >"$OUT/robot_2_xterm.log" 2>&1 &
ROBOT2_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 45s python3 scripts/ci_ros_graph_evidence.py "$OUT"
sleep 1
timeout --kill-after=5s 10s import -window root "$OUT/dual_robot_teleop.png"
for pid in "$ROBOT1_XTERM_PID" "$ROBOT2_XTERM_PID" "$FANOUT_PID" "$LAUNCH_PID" "$XVFB_PID"; do
  pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
  if [[ -n "$pgid" ]]; then kill -INT -- "-$pgid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true; fi
done
echo '10/30 dual-robot ROS graph and teleop fanout integration completed.'
