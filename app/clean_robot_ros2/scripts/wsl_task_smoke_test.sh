#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

launch_pid=""

cleanup() {
  if [[ -n "${launch_pid}" ]]; then
    kill -INT -- "-${launch_pid}" 2>/dev/null || true
    for _ in $(seq 1 24); do
      if ! kill -0 "${launch_pid}" 2>/dev/null; then
        wait "${launch_pid}" 2>/dev/null || true
        return
      fi
      sleep 0.25
    done
    kill -TERM -- "-${launch_pid}" 2>/dev/null || true
    wait "${launch_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

setsid ros2 launch cleaning_task_manager task_demo.launch.py \
  >/tmp/clean_robot_task.log 2>&1 &
launch_pid=$!

before_x=""
before_y=""
for _ in $(seq 1 80); do
  if timeout 4 ros2 topic echo /odom nav_msgs/msg/Odometry \
      --once --no-daemon --field pose.pose.position \
      >/tmp/clean_robot_task_odom_before.yaml 2>/dev/null; then
    before_x="$(awk '/^x:/{print $2; exit}' /tmp/clean_robot_task_odom_before.yaml)"
    before_y="$(awk '/^y:/{print $2; exit}' /tmp/clean_robot_task_odom_before.yaml)"
    break
  fi
  sleep 0.5
done

if [[ -z "${before_x}" || -z "${before_y}" ]]; then
  echo "Odometry was not available." >&2
  tail -240 /tmp/clean_robot_task.log >&2
  exit 1
fi

if ! python3 "${script_dir}/wait_for_approach.py" --timeout 90 \
    >/tmp/clean_robot_task_complete.txt 2>&1; then
  echo "Target approach did not succeed." >&2
  cat /tmp/clean_robot_task_complete.txt 2>/dev/null >&2 || true
  tail -300 /tmp/clean_robot_task.log >&2
  exit 1
fi

timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry \
  --once --no-daemon --field pose.pose.position \
  >/tmp/clean_robot_task_odom_after.yaml
after_x="$(awk '/^x:/{print $2; exit}' /tmp/clean_robot_task_odom_after.yaml)"
after_y="$(awk '/^y:/{print $2; exit}' /tmp/clean_robot_task_odom_after.yaml)"

python3 - "${before_x}" "${before_y}" "${after_x}" "${after_y}" <<'PY'
import math
import sys

before_x, before_y, after_x, after_y = map(float, sys.argv[1:])
distance = math.hypot(after_x - before_x, after_y - before_y)
if distance < 0.25:
    raise SystemExit(f"Approach reported success but odometry moved only {distance:.3f} m")
print(
    "Perception-to-navigation check passed: "
    f"odom ({before_x:.3f}, {before_y:.3f}) -> "
    f"({after_x:.3f}, {after_y:.3f}), distance={distance:.3f} m"
)
PY
