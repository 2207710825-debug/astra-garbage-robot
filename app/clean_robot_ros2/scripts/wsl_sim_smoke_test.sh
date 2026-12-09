#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

gz sdf -k "${CLEAN_ROBOT_ROS2_WS}/src/cleaning_simulation/worlds/restaurant.sdf" \
  >/dev/null

launch_pid=""

cleanup() {
  if [[ -n "${launch_pid}" ]]; then
    kill -INT -- "-${launch_pid}" 2>/dev/null || true
    for _ in $(seq 1 20); do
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

setsid ros2 launch cleaning_simulation restaurant.launch.py \
  >/tmp/clean_robot_restaurant.log 2>&1 &
launch_pid=$!

world_ready=0
for _ in $(seq 1 40); do
  if gz service -l 2>/dev/null | grep -q "/world/restaurant/control"; then
    world_ready=1
    break
  fi
  sleep 0.5
done

if [[ "${world_ready}" -ne 1 ]]; then
  echo "Restaurant world did not become ready." >&2
  tail -100 /tmp/clean_robot_restaurant.log >&2
  exit 1
fi

required_topics=(/clock /odom /scan /cmd_vel /camera/image /camera/depth_image /camera/camera_info)
topic_list="$(ros2 topic list --no-daemon --spin-time 4)"
for topic in "${required_topics[@]}"; do
  if ! grep -qx "${topic}" <<<"${topic_list}"; then
    echo "Missing ROS 2 topic: ${topic}" >&2
    printf '%s\n' "${topic_list}" >&2
    exit 1
  fi
done

timeout 10 ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --no-daemon >/dev/null
timeout 10 ros2 topic echo /camera/camera_info sensor_msgs/msg/CameraInfo --once --no-daemon >/dev/null
before_x="$(timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry \
  --once --no-daemon --field pose.pose.position | awk '/^x:/{print $2; exit}')"

set +e
timeout 2 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.25, y: 0.0}, angular: {z: 0.0}}" >/dev/null
publish_status=$?
set -e
if [[ "${publish_status}" -ne 0 && "${publish_status}" -ne 124 ]]; then
  echo "Failed to publish the velocity command." >&2
  exit "${publish_status}"
fi
sleep 1

after_x="$(timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry \
  --once --no-daemon --field pose.pose.position | awk '/^x:/{print $2; exit}')"

python - "${before_x}" "${after_x}" <<'PY'
import sys

before_x = float(sys.argv[1])
after_x = float(sys.argv[2])
if after_x - before_x < 0.05:
    raise SystemExit(f"Robot did not move far enough: before={before_x}, after={after_x}")
print(f"Robot motion check passed: x {before_x:.3f} -> {after_x:.3f} m")
PY

echo "Restaurant world, ROS-Gazebo bridge, sensors, odometry, and command topic checks passed."
