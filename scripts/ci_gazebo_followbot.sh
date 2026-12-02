#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
export XDG_RUNTIME_DIR=/tmp/followbot-runtime
mkdir -p "$XDG_RUNTIME_DIR" /tmp/followbot_evidence
chmod 700 "$XDG_RUNTIME_DIR"
OUT=/tmp/followbot_evidence
COURSE=/tmp/followbot_course
cp -a "$PWD/resources/11月27日实验/followbot_course" "$COURSE"
MODEL_SHARE="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
MODEL_FILE="$MODEL_SHARE/models/turtlebot3_waffle/model.sdf"
colcon build --base-paths labs/11-27-followbot/visual_follow --build-base /tmp/followbot_build --install-base /tmp/followbot_install
source /tmp/followbot_install/setup.bash
export GAZEBO_MODEL_PATH="$COURSE/models:$MODEL_SHARE/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="$(ros2 pkg prefix gazebo_ros)/lib:${GAZEBO_PLUGIN_PATH:-}"
XVFB_PID= GZ_PID= RSP_PID= SPAWN_PID= FOLLOW_PID= DISTURB_PID=
cleanup() {
  local pid pgid shell_pgid
  shell_pgid="$(ps -o pgid= -p "$BASHPID" 2>/dev/null | tr -d ' ' || true)"
  # Stop ROS/Gazebo processes first; keep Xvfb alive until Gazebo has exited.
  for pid in "$DISTURB_PID" "$FOLLOW_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then kill -INT -- "-$pgid" 2>/dev/null || true; else kill -INT "$pid" 2>/dev/null || true; fi
  done
  sleep 2
  for pid in "$DISTURB_PID" "$FOLLOW_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then kill -KILL -- "-$pgid" 2>/dev/null || true; else kill -KILL "$pid" 2>/dev/null || true; fi
  done
  if [[ -n "$XVFB_PID" ]]; then
    kill -INT "$XVFB_PID" 2>/dev/null || true
    sleep 1
    kill -KILL "$XVFB_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

echo '[1/4] Starting Xvfb and headless Gazebo course world'
setsid Xvfb :99 -screen 0 1280x800x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
sleep 2
# Lower the camera slightly and reduce its resolution for repeatable CI capture.
sed -i 's/<width>1920<\//<width>640<\//; s/<height>1080<\//<height>360<\//' "$MODEL_FILE"
python3 - "$MODEL_FILE" <<'PY'
from pathlib import Path
import sys
model = Path(sys.argv[1])
content = model.read_text(encoding='utf-8')
marker = '<sensor name="camera" type="camera">'
if marker not in content:
    raise SystemExit('TurtleBot3 camera sensor block not found')
content = content.replace(marker, marker + '\n        <pose>0 0 0 0 0.25 0</pose>', 1)
model.write_text(content, encoding='utf-8')
PY
test -f "$(ros2 pkg prefix gazebo_ros)/lib/libgazebo_ros_factory.so"
test -f "$(ros2 pkg prefix gazebo_ros)/lib/libgazebo_ros_state.so"
python3 - "$COURSE/worlds/course_ros2.world" <<'PY'
from pathlib import Path
import sys
world = Path(sys.argv[1])
content = world.read_text(encoding='utf-8')
marker = '<world name="default">'
plugin = '<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"/>'
if marker not in content:
    raise SystemExit('course world has no default world element')
if plugin not in content:
    content = content.replace(marker, marker + '\n    ' + plugin, 1)
world.write_text(content, encoding='utf-8')
PY
setsid gzserver --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so -s libgazebo_ros_force_system.so "$COURSE/worlds/course_ros2.world" >"$OUT/gzserver.log" 2>&1 &
GZ_PID=$!
for attempt in $(seq 1 40); do
  if ros2 service list 2>/dev/null | grep -qx '/spawn_entity'; then break; fi
  sleep 1
done
if ! ros2 service list 2>/dev/null | grep -qx '/spawn_entity'; then
  ros2 service list >"$OUT/services_before_spawn.txt" 2>&1 || true
  echo 'Gazebo factory service /spawn_entity did not become available.' >&2
  exit 1
fi

echo '[2/4] Spawning TurtleBot3 on the supplied closed-loop yellow course'
setsid ros2 run gazebo_ros spawn_entity.py -entity waffle -file "$MODEL_FILE" -x 0.0 -y 0.0 -z 0.01 -Y 0.0 >"$OUT/spawn.log" 2>&1
for attempt in $(seq 1 45); do
  if ros2 topic type /camera/image_raw 2>/dev/null | grep -qx 'sensor_msgs/msg/Image'; then break; fi
  sleep 1
done
timeout --kill-after=5s 20s ros2 topic echo /camera/image_raw sensor_msgs/msg/Image --once >/dev/null

echo '[3/4] Running the real visual controller and collecting camera/debug topics'
setsid ros2 launch visual_follow follow_line.launch.py >"$OUT/follow_line.log" 2>&1 &
FOLLOW_PID=$!
setsid timeout --kill-after=5s 70s python3 scripts/ci_disturb_followbot.py "$OUT" >"$OUT/followbot_disturbance.log" 2>&1 &
DISTURB_PID=$!
timeout --kill-after=5s 55s python3 scripts/ci_capture_followbot.py "$OUT"
wait "$DISTURB_PID"
DISTURB_PID=

echo '[4/4] Captured real camera, annotated image, yellow mask and controller metrics'
for image in "$OUT"/*.png; do identify "$image"; done
echo 'Follow-bot Gazebo integration completed; artifacts are in /tmp/followbot_evidence.'
