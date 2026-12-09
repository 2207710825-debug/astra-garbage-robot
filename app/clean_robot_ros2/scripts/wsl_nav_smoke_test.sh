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

setsid ros2 launch cleaning_simulation navigation.launch.py \
  >/tmp/clean_robot_navigation.log 2>&1 &
launch_pid=$!

map_ready=0
for _ in $(seq 1 120); do
  if ros2 topic list --no-daemon --spin-time 1 2>/dev/null | grep -qx "/map"; then
    map_ready=1
    break
  fi
  sleep 0.5
done

if [[ "${map_ready}" -ne 1 ]]; then
  echo "SLAM map did not become ready." >&2
  tail -200 /tmp/clean_robot_navigation.log >&2
  exit 1
fi

required_lifecycle_nodes=(
  slam_toolbox
  controller_server
  planner_server
  behavior_server
  velocity_smoother
  collision_monitor
  bt_navigator
)

for node in "${required_lifecycle_nodes[@]}"; do
  state=""
  for _ in $(seq 1 40); do
    state="$(
      timeout 5 ros2 service call "/${node}/get_state" \
        lifecycle_msgs/srv/GetState "{}" 2>/dev/null \
        | grep -o "label='[^']*'" | tail -1 || true
    )"
    if [[ "${state}" == "label='active'" ]]; then
      break
    fi
    sleep 0.5
  done
  if [[ "${state}" != "label='active'" ]]; then
    echo "Lifecycle node is not active: ${node} (${state:-no response})" >&2
    tail -240 /tmp/clean_robot_navigation.log >&2
    exit 1
  fi
done

map_width="$(
  timeout 10 ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
    --once --no-daemon --field info.width | awk 'NF && $1 != "---" {print $1; exit}'
)"
map_height="$(
  timeout 10 ros2 topic echo /map nav_msgs/msg/OccupancyGrid \
    --once --no-daemon --field info.height | awk 'NF && $1 != "---" {print $1; exit}'
)"
if [[ "${map_width}" -le 0 || "${map_height}" -le 0 ]]; then
  echo "SLAM returned an empty map: ${map_width}x${map_height}" >&2
  exit 1
fi

before_x="$(
  timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry \
    --once --no-daemon --field pose.pose.position.x | awk 'NF && $1 != "---" {print $1; exit}'
)"

python "${script_dir}/nav_goal_client.py" --x 1.0 --y 0.0

after_x="$(
  timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry \
    --once --no-daemon --field pose.pose.position.x | awk 'NF && $1 != "---" {print $1; exit}'
)"

python - "${before_x}" "${after_x}" "${map_width}" "${map_height}" <<'PY'
import sys

before_x = float(sys.argv[1])
after_x = float(sys.argv[2])
width = int(sys.argv[3])
height = int(sys.argv[4])
distance = after_x - before_x
if distance < 0.5:
    raise SystemExit(
        f"Nav2 action reported success but odometry moved only {distance:.3f} m"
    )
print(
    f"Nav2 integration check passed: map={width}x{height}, "
    f"odom x {before_x:.3f} -> {after_x:.3f} m"
)
PY
