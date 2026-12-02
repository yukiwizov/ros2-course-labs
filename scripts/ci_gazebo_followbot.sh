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
XVFB_PID= GZ_PID= RSP_PID= SPAWN_PID= FOLLOW_PID=
cleanup() {
  local pid pgid shell_pgid
  shell_pgid="$(ps -o pgid= -p "$BASHPID" 2>/dev/null | tr -d ' ' || true)"
  for pid in "$FOLLOW_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID" "$XVFB_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then kill -INT -- "-$pgid" 2>/dev/null || true; else kill -INT "$pid" 2>/dev/null || true; fi
  done
  sleep 1
  for pid in "$FOLLOW_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID" "$XVFB_PID"; do
    [[ -n "$pid" ]] || continue
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ' || true)"
    if [[ -n "$pgid" && "$pgid" != "$shell_pgid" ]]; then kill -KILL -- "-$pgid" 2>/dev/null || true; else kill -KILL "$pid" 2>/dev/null || true; fi
  done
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
content = content.replace(marker, marker + '\n        <pose>0 0 0 0 0.60 0</pose>', 1)
model.write_text(content, encoding='utf-8')
PY
test -f "$(ros2 pkg prefix gazebo_ros)/lib/libgazebo_ros_factory.so"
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

echo '[2/4] Spawning TurtleBot3 and a real yellow floor stripe in its camera view'
setsid ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true >"$OUT/state_publisher.log" 2>&1 &
RSP_PID=$!
sleep 2
timeout --kill-after=5s 20s ros2 run gazebo_ros spawn_entity.py -entity waffle -file "$MODEL_FILE" -x 1.0 -y 6.63 -z 0.01 -Y 0.0 >"$OUT/spawn.log" 2>&1
cat >"$OUT/ci_yellow_stripe.sdf" <<'SDF'
<sdf version="1.6">
  <model name="ci_yellow_stripe">
    <static>true</static>
    <link name="link">
      <visual name="yellow_line">
        <geometry><box><size>4.7 0.06 0.008</size></box></geometry>
        <material><ambient>1 1 0 1</ambient><diffuse>1 1 0 1</diffuse><specular>0 0 0 1</specular></material>
      </visual>
    </link>
  </model>
</sdf>
SDF
timeout --kill-after=5s 20s ros2 run gazebo_ros spawn_entity.py -entity ci_yellow_stripe -file "$OUT/ci_yellow_stripe.sdf" -x 3.65 -y 6.565 -z -0.045 >"$OUT/stripe_spawn.log" 2>&1
for attempt in $(seq 1 45); do
  if ros2 topic type /camera/image_raw 2>/dev/null | grep -qx 'sensor_msgs/msg/Image'; then break; fi
  sleep 1
done
timeout --kill-after=5s 20s ros2 topic echo /camera/image_raw sensor_msgs/msg/Image --once >/dev/null

echo '[3/4] Running the real visual controller and collecting camera/debug topics'
setsid ros2 launch visual_follow follow_line.launch.py >"$OUT/follow_line.log" 2>&1 &
FOLLOW_PID=$!
timeout --kill-after=5s 30s python3 scripts/ci_capture_followbot.py "$OUT"

echo '[4/4] Captured real camera, annotated image, yellow mask and controller metrics'
for image in "$OUT"/*.png; do identify "$image"; done
echo 'Follow-bot Gazebo integration completed; artifacts are in /tmp/followbot_evidence.'
