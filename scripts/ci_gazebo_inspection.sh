#!/usr/bin/env bash
set -eo pipefail

export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash
source /tmp/final-project-install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
export XDG_RUNTIME_DIR=/tmp/inspection-runtime
export ROS_DOMAIN_ID=46
OUT=/tmp/inspection_evidence
MAP_FILE=/tmp/mapping_artifacts/map.yaml
mkdir -p "$OUT" "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR"
test -f "$MAP_FILE"
test -f /tmp/mapping_artifacts/map.pgm
cp "$MAP_FILE" "$OUT/map.yaml"
cp /tmp/mapping_artifacts/map.pgm "$OUT/map.pgm"
/usr/bin/python3 scripts/validate_nav_map.py "$MAP_FILE" >"$OUT/map_validation.txt"

MODEL_SHARE="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
export GAZEBO_MODEL_PATH="$MODEL_SHARE/models:${GAZEBO_MODEL_PATH:-}"
WORLD_FILE="$GITHUB_WORKSPACE/final_ws/worlds/turtlebot3_docking.world"
test -f "$WORLD_FILE"
setsid Xvfb :99 -screen 0 1440x900x24 -nolisten tcp >"$OUT/xvfb.log" 2>&1 &
XVFB_PID=$!
export DISPLAY=:99
setsid ros2 launch gazebo_ros gzserver.launch.py world:="$WORLD_FILE" >"$OUT/gzserver.log" 2>&1 &
GZ_PID=$!
RSP_PID=""
SPAWN_PID=""
NAV2_PID=""
SCHEDULER_PID=""
GUI_PID=""
cleanup() {
  if [[ -d /tmp/inspection_debug ]]; then
    cp /tmp/inspection_debug/*.png "$OUT/" 2>/dev/null || true
  fi
  for pid in "$GUI_PID" "$SCHEDULER_PID" "$NAV2_PID" "$SPAWN_PID" "$RSP_PID" "$GZ_PID" "$XVFB_PID"; do
    if [[ -n "$pid" ]]; then
      kill -INT -- "-$pid" 2>/dev/null || true
      sleep 1
      kill -KILL -- "-$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT

for attempt in $(seq 1 45); do
  if ros2 service list 2>/dev/null | grep -qx '/spawn_entity'; then break; fi
  sleep 1
done
ros2 service list 2>/dev/null | grep -qx '/spawn_entity'
setsid ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true >"$OUT/state_publisher.log" 2>&1 &
RSP_PID=$!
sleep 3
setsid ros2 run gazebo_ros spawn_entity.py -entity waffle_pi -file "$MODEL_SHARE/models/turtlebot3_waffle_pi/model.sdf" -x -2.0 -y -0.5 -z 0.01 >"$OUT/spawn.log" 2>&1 &
SPAWN_PID=$!
for attempt in $(seq 1 45); do
  if ros2 topic type /scan 2>/dev/null | grep -qx 'sensor_msgs/msg/LaserScan'; then break; fi
  sleep 1
done
timeout --kill-after=5s 20s ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --qos-reliability best_effort >/dev/null
timeout --kill-after=5s 20s ros2 topic echo /camera/image_raw sensor_msgs/msg/Image --once --qos-reliability best_effort >/dev/null
ros2 topic info /camera/image_raw --verbose >"$OUT/camera_topic_info.txt"
timeout --kill-after=3s 8s ros2 topic hz /camera/image_raw >"$OUT/camera_topic_hz.txt" 2>&1 || true

echo '[1/5] Launching Nav2 headlessly with the previously generated course map'
# The TurtleBot3 convenience launch always starts RViz as a separate process.
# This CI job only needs Nav2 actions/services; omitting RViz substantially
# reduces memory pressure alongside Gazebo's software-rendered camera.
NAV2_PARAMS="$(ros2 pkg prefix turtlebot3_navigation2)/share/turtlebot3_navigation2/param/humble/waffle_pi.yaml"
test -f "$NAV2_PARAMS"
NAV2_DOCKING_PARAMS="$OUT/nav2_docking_params.yaml"
/usr/bin/python3 scripts/prepare_nav2_docking_params.py \
  --input "$NAV2_PARAMS" --output "$NAV2_DOCKING_PARAMS" \
  --xy-goal-tolerance 0.05 --yaw-goal-tolerance 0.05 \
  >"$OUT/nav2_docking_params.log"
setsid ros2 launch nav2_bringup bringup_launch.py \
  map:="$MAP_FILE" params_file:="$NAV2_DOCKING_PARAMS" use_sim_time:=true \
  >"$OUT/nav2_launch.log" 2>&1 &
NAV2_PID=$!
sleep 15

echo '[2/5] Initializing AMCL and verifying the known reachable map corridor'
timeout --kill-after=10s 240s /usr/bin/python3 scripts/ci_nav2_goal.py --ros-args -p use_sim_time:=true >"$OUT/nav2_initialization.log" 2>&1
cp /tmp/nav2_evidence/nav2_map_plan.png "$OUT/nav2_initialization_plan.png"

echo '[3/5] Starting the inspection scheduler and independent station task node'
setsid ros2 launch inspection_robot inspection.launch.py >"$OUT/inspection_scheduler.log" 2>&1 &
SCHEDULER_PID=$!
ready=false
for attempt in $(seq 1 45); do
  if ros2 service list 2>/dev/null | grep -qx '/inspection/status' \
    && ros2 service list 2>/dev/null | grep -qx '/inspection/dock' \
    && ros2 action list 2>/dev/null | grep -qx '/inspection'; then
    ready=true
    break
  fi
  sleep 1
done
if [[ "$ready" != true ]]; then
  echo 'Inspection scheduler did not expose its action and status service.' >&2
  cat "$OUT/inspection_scheduler.log"
  exit 1
fi
camera_callback_ready=false
for attempt in $(seq 1 30); do
  if grep -q '\[CAMERA\] frames=1' "$OUT/inspection_scheduler.log"; then
    camera_callback_ready=true
    break
  fi
  sleep 1
done
if [[ "$camera_callback_ready" != true ]]; then
  echo 'Gazebo camera topic exists, but the docking node received no image callback.' >&2
  cat "$OUT/camera_topic_info.txt" "$OUT/camera_topic_hz.txt" "$OUT/inspection_scheduler.log"
  exit 1
fi
pose_ready=false
for attempt in $(seq 1 30); do
  if ros2 run inspection_robot inspection_cli status query 2>/dev/null \
    | grep -q 'accepting_tasks=True'; then
    pose_ready=true
    break
  fi
  sleep 0.5
done
if [[ "$pose_ready" != true ]]; then
  echo 'Scheduler did not receive the AMCL initial pose.' >&2
  cat "$OUT/inspection_scheduler.log"
  exit 1
fi
ros2 run inspection_robot inspection_cli status query >"$OUT/status_before.txt"
ros2 run inspection_robot inspection_cli status disable >"$OUT/status_disabled.txt"
grep -q 'accepting_tasks=False' "$OUT/status_disabled.txt"
ros2 run inspection_robot inspection_cli status enable >"$OUT/status_enabled.txt"
grep -q 'accepting_tasks=True' "$OUT/status_enabled.txt"

echo '[4/5] Running three real Nav2 station visits, LaserScan inspections and return-to-start'
set +e
timeout --signal=INT --kill-after=10s 360s ros2 run inspection_robot inspection_cli submit \
  --stations "A:-1.5,-1.5,1.5707963;B:-1.5,-0.5,1.5707963;C:-1.5,0.5,1.5707963" \
  --ros-args -p use_sim_time:=true >"$OUT/inspection_success.log" 2>&1
INSPECTION_STATUS=$?
set -e
INSPECTION_CHECKS=0
if [[ "$INSPECTION_STATUS" -eq 0 ]] \
  && grep -q 'All checks passed' "$OUT/inspection_success.log" \
  && grep -q 'A: Inspection passed' "$OUT/inspection_success.log" \
  && grep -q 'B: Inspection passed' "$OUT/inspection_success.log" \
  && grep -q 'C: Inspection passed' "$OUT/inspection_success.log" \
  && grep -q '\[DOCK\] success station=A' "$OUT/inspection_scheduler.log" \
  && grep -q '\[DOCK\] success station=B' "$OUT/inspection_scheduler.log" \
  && grep -q '\[DOCK\] success station=C' "$OUT/inspection_scheduler.log" \
  && grep -q '\[DOCK_ERROR\]' "$OUT/inspection_scheduler.log" \
  && grep -q 'DOCKING' "$OUT/inspection_scheduler.log"; then
  INSPECTION_CHECKS=1
else
  echo "Three-station inspection did not pass (exit=$INSPECTION_STATUS); continuing with independent scheduler tests." \
    | tee "$OUT/three_station_status.txt"
  cat "$OUT/inspection_success.log" >> "$OUT/three_station_status.txt"
fi

REPEATABILITY_STATUS=SKIPPED
# Never start a second Nav2 client while the previous scheduler action may
# still own the navigation stack. Wait for an explicit IDLE state first.
SCHEDULER_IDLE=false
for attempt in $(seq 1 90); do
  if ros2 run inspection_robot inspection_cli status query 2>/dev/null \
    | grep -q 'state=IDLE accepting_tasks=True'; then
    SCHEDULER_IDLE=true
    break
  fi
  sleep 1
done
if [[ "$SCHEDULER_IDLE" != true ]]; then
  echo 'Scheduler did not return to IDLE within 90 seconds; repeatability and cancellation tests are unsafe to start.' \
    | tee "$OUT/scheduler_idle_timeout.txt"
  echo 'repeatability=SKIPPED (scheduler not idle)' > "$OUT/repeatability_status.txt"
  exit 1
fi
if [[ "$INSPECTION_CHECKS" -eq 1 ]]; then
  # Station B is used because its visual docking has been reproducible in
  # integration evidence; every trial starts from the same Nav2 staging pose.
  mkdir -p "$OUT/docking_repeatability"
  set +e
  /usr/bin/python3 scripts/evaluate_docking_repeatability.py \
    --station B --x -1.5 --y -0.5 --yaw 1.5707963 \
    --staging-x -1.5 --staging-y -1.5 --staging-yaw 1.5707963 \
    --restore-x -2.0 --restore-y -0.5 --restore-yaw 0.0 \
    --trials 3 --output-dir "$OUT/docking_repeatability" \
    > "$OUT/docking_repeatability.log" 2>&1
  REPEATABILITY_EXIT=$?
  set -e
  cat "$OUT/docking_repeatability.log"
  if [[ "$REPEATABILITY_EXIT" -eq 0 ]] \
    && grep -q 'repeatability=PASS' "$OUT/docking_repeatability/docking_repeatability_metrics.txt"; then
    REPEATABILITY_STATUS=PASSED
  else
    REPEATABILITY_STATUS=FAILED
    echo "Repeatability/disturbance recovery failed (exit=$REPEATABILITY_EXIT)." \
      | tee "$OUT/repeatability_status.txt"
  fi
else
  echo 'repeatability=SKIPPED (three-station core acceptance failed)' \
    | tee "$OUT/repeatability_status.txt"
fi
# Record return-to-start independently of the three-station result. A task
# may correctly return to its initial pose even when one or more stations fail.
set +e
grep -q '\[STATE\].*-> RETURNING' "$OUT/inspection_scheduler.log"
RETURNING_SEEN=$?
grep -q '\[STATE\] RETURNING -> IDLE' "$OUT/inspection_scheduler.log"
RETURNED_IDLE=$?
set -e
RETURN_STATUS=FAILED
if [[ "$RETURNING_SEEN" -eq 0 && "$RETURNED_IDLE" -eq 0 ]]; then
  RETURN_STATUS=PASSED
fi
echo '[5/6] Canceling a second in-progress task from a separate CLI process'
set +e
timeout --signal=INT --kill-after=10s 120s ros2 run inspection_robot inspection_cli submit \
  --stations "CancelA:-1.5,-1.5,1.5707963;CancelB:-1.5,-0.5,1.5707963;CancelC:-1.5,0.5,1.5707963" \
  --ros-args -p use_sim_time:=true >"$OUT/inspection_cancel_client.log" 2>&1 &
CLIENT_PID=$!
set -e
cancel_ready=false
for attempt in $(seq 1 40); do
  if grep -q 'Going to station CancelA' "$OUT/inspection_scheduler.log"; then
    cancel_ready=true
    break
  fi
  if ! kill -0 "$CLIENT_PID" 2>/dev/null; then break; fi
  sleep 0.25
done
if [[ "$cancel_ready" != true ]]; then
  echo 'Cancellation test task did not enter navigation.' >&2
  cat "$OUT/inspection_cancel_client.log"
  exit 1
fi
sleep 0.5
set +e
ros2 run inspection_robot inspection_cli submit \
  --stations "RejectedA:-1.5,-1.5,1.5707963;RejectedB:-1.5,-0.5,1.5707963;RejectedC:-1.5,0.5,1.5707963" \
  --ros-args -p use_sim_time:=true >"$OUT/concurrent_rejection.log" 2>&1
REJECT_STATUS=$?
set -e
if [[ "$REJECT_STATUS" -ne 2 ]]; then
  echo "Second concurrent task was not rejected (exit=$REJECT_STATUS)." >&2
  cat "$OUT/concurrent_rejection.log"
  exit 1
fi
grep -q 'Inspection task rejected' "$OUT/concurrent_rejection.log"
ros2 run inspection_robot inspection_cli cancel >"$OUT/cancel_request.log" 2>&1
set +e
wait "$CLIENT_PID"
CLIENT_STATUS=$?
set -e
if [[ "$CLIENT_STATUS" -eq 0 ]]; then
  echo 'Canceled task unexpectedly reported success.' >&2
  exit 1
fi
grep -q 'Inspection task canceled' "$OUT/inspection_cancel_client.log"
for attempt in $(seq 1 30); do
  if grep -q 'state=IDLE accepting_tasks=True' <(ros2 run inspection_robot inspection_cli status query 2>/dev/null); then
    break
  fi
  sleep 0.5
done
ros2 run inspection_robot inspection_cli status query >"$OUT/status_after_cancel.txt"
grep -q 'state=IDLE' "$OUT/status_after_cancel.txt"
# The job runs Gazebo headlessly for navigation, so Xvfb's root window is
# blank until a GUI client attaches. Start gzclient only after the robot tests
# finish, capture the actual scene if rendering succeeds, then shut it down.
echo '[6/6] Capturing the Gazebo scene for submission evidence'
if command -v gzclient >/dev/null 2>&1; then
  setsid gzclient --verbose >"$OUT/gzclient.log" 2>&1 &
  GUI_PID=$!
  sleep 8
  if kill -0 "$GUI_PID" 2>/dev/null; then
    timeout --kill-after=5s 10s import -window root "$OUT/gazebo_scene.png" || true
  fi
  kill -INT -- "-$GUI_PID" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$GUI_PID" 2>/dev/null || true
  GUI_PID=""
  if [[ -f "$OUT/gazebo_scene.png" ]]; then
    if ! /usr/bin/python3 - "$OUT/gazebo_scene.png" <<'PY'
from PIL import Image, ImageStat
import sys
image = Image.open(sys.argv[1]).convert("RGB")
if max(ImageStat.Stat(image).stddev) < 2.0:
    raise SystemExit("Gazebo screenshot is blank; discard it.")
PY
    then
      rm -f "$OUT/gazebo_scene.png"
      echo 'Gazebo GUI screenshot was blank; camera frames and Nav2 plan remain available.'
    fi
  fi
else
  echo 'gzclient is unavailable; retaining camera frames and Nav2 plan as visual evidence.'
fi

cp "$OUT/inspection_scheduler.log" "$OUT/state_transition_log.txt"
cp "$OUT/inspection_scheduler.log" "$OUT/docking_error_log.txt"
{
  if [[ "$INSPECTION_CHECKS" -eq 1 ]]; then
    echo 'three_station_nav2_inspection=PASSED'
    echo 'visual_docking_A_B_C=PASSED'
  else
    echo "three_station_nav2_inspection=FAILED (exit=$INSPECTION_STATUS)"
    echo 'visual_docking_A_B_C=FAILED_OR_INCOMPLETE'
  fi
  echo "return_to_start=$RETURN_STATUS"
  echo "docking_repeatability=$REPEATABILITY_STATUS"
  echo 'external_action_cancel=PASSED'
  echo 'concurrent_goal_rejection=PASSED'
  echo 'scheduler_recovered_to_idle=PASSED'
} >"$OUT/inspection_metrics.txt"
cat "$OUT/inspection_metrics.txt"
if [[ "$INSPECTION_CHECKS" -ne 1 || "$REPEATABILITY_STATUS" == FAILED ]]; then
  echo 'Scheduler auxiliary tests completed; core inspection acceptance remains failed.' >&2
  exit 1
fi
echo 'Final-project Nav2 inspection integration passed.'
