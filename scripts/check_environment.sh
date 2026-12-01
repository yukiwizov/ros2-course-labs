#!/usr/bin/env bash
set -eo pipefail

echo '=== ROS 2 Course Labs environment check ==='

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo '[FAIL] /opt/ros/humble/setup.bash not found'
  exit 1
fi

if command -v ros2 >/dev/null 2>&1; then echo "[ OK ] ros2: $(command -v ros2)"; else echo "[FAIL] ros2 command not found"; exit 1; fi
if [[ "${ROS_DISTRO:-}" == "humble" ]]; then echo "[ OK ] ROS_DISTRO=humble"; else echo "[FAIL] ROS_DISTRO is ${ROS_DISTRO:-unset}, expected humble"; fi
if command -v colcon >/dev/null 2>&1; then echo "[ OK ] colcon: $(command -v colcon)"; else echo "[WARN] install python3-colcon-common-extensions"; fi
if command -v rosdep >/dev/null 2>&1; then echo "[ OK ] rosdep: $(command -v rosdep)"; else echo "[WARN] install python3-rosdep"; fi
if [[ "${TURTLEBOT3_MODEL:-}" == "waffle" ]]; then echo "[ OK ] TURTLEBOT3_MODEL=waffle"; else echo "[WARN] TURTLEBOT3_MODEL is ${TURTLEBOT3_MODEL:-unset}, expected waffle"; fi

python3 - <<'PY'
import importlib.util
for module in ("rclpy", "cv2", "cv_bridge", "numpy", "yaml"):
    found = importlib.util.find_spec(module) is not None
    status = " OK " if found else "WARN"
    print(f"[{status}] Python module: {module}")
PY

for package in gazebo_ros turtlebot3_gazebo turtlebot3_navigation2 nav2_bringup nav2_map_server nav2_simple_commander slam_toolbox cv_bridge rqt_image_view; do
  if ros2 pkg prefix "$package" >/dev/null 2>&1; then echo "[ OK ] ROS package: $package"; else echo "[WARN] ROS package missing: $package"; fi
done

for executable in gazebo gzserver; do
  if command -v "$executable" >/dev/null 2>&1; then echo "[ OK ] executable: $executable"; else echo "[WARN] executable missing: $executable"; fi
done

for file in "$HOME/lab3_ws/map.pgm" "$HOME/lab3_ws/map.yaml"; do
  if [[ -f "$file" ]]; then echo "[ OK ] course map file: $file"; else echo "[WARN] course map not present yet: $file"; fi
done

echo 'This checks package availability only; it does not prove that a lab builds or runs.'
