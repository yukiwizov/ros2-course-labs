#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /tmp/patrol_install/setup.bash
export XDG_RUNTIME_DIR=/tmp/patrol-runtime
mkdir -p "$XDG_RUNTIME_DIR" /tmp/patrol_evidence
chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/patrol_evidence
setsid Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
setsid python3 scripts/ci_patrol_odom_sim.py "$OUT" >"$OUT/point_robot_sim.log" 2>&1 &
SIM_PID=$!
sleep 1
setsid ros2 run patrol_robot patrol_node >"$OUT/patrol_node.log" 2>&1 &
PATROL_PID=$!
sleep 3
setsid xterm -T "Patrol mode" -geometry 80x25+0+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /patrol/mode std_msgs/msg/String' >"$OUT/mode_xterm.log" 2>&1 &
MODE_XTERM_PID=$!
setsid xterm -T "Patrol cmd_vel" -geometry 80x25+640+0 -e bash -lc 'source /opt/ros/humble/setup.bash; ros2 topic echo /cmd_vel geometry_msgs/msg/Twist' >"$OUT/cmd_xterm.log" 2>&1 &
CMD_XTERM_PID=$!
sleep 2
timeout --kill-after=5s 90s python3 scripts/ci_patrol_evidence.py
sleep 1
timeout --kill-after=5s 10s import -window root "$OUT/patrol_final.png"
for pid in "$MODE_XTERM_PID" "$CMD_XTERM_PID" "$PATROL_PID" "$SIM_PID" "$XVFB_PID"; do
  pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
  if [[ -n "$pgid" ]]; then kill -INT -- "-$pgid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true; fi
done
sleep 1
sleep 1
echo '11/6 patrol action, mode service, keyboard teleop and 2-D point-robot integration completed.'
