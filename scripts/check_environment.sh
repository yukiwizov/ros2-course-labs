#!/usr/bin/env bash
set -u

echo "=== ROS 2 Course Labs environment check ==="

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo "[FAIL] /opt/ros/humble/setup.bash not found"
  exit 1
fi

if command -v ros2 >/dev/null 2>&1; then
  echo "[ OK ] ros2: $(command -v ros2)"
else
  echo "[FAIL] ros2 command not found"
  exit 1
fi

if [[ "${ROS_DISTRO:-}" == "humble" ]]; then
  echo "[ OK ] ROS_DISTRO=humble"
else
  echo "[FAIL] ROS_DISTRO is '${ROS_DISTRO:-unset}', expected humble"
fi

if command -v colcon >/dev/null 2>&1; then
  echo "[ OK ] colcon: $(command -v colcon)"
else
  echo "[WARN] colcon not found; install python3-colcon-common-extensions"
fi

python3 - <<'PY'
import importlib.util
for module in ("rclpy", "cv2", "cv_bridge", "numpy"):
    found = importlib.util.find_spec(module) is not None
    print(f"[{' OK ' if found else 'WARN'}] Python module: {module}")
PY

for package in nav2_bringup turtlebot3_navigation2 turtlebot3_cartographer; do
  if ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "[ OK ] ROS package: $package"
  else
    echo "[WARN] ROS package missing: $package"
  fi
done

echo
echo "This script checks package availability only; it does not prove that a lab builds or runs."
