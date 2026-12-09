#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

talker_pid=""
gazebo_pid=""

cleanup() {
  if [[ -n "${talker_pid}" ]]; then
    kill "${talker_pid}" 2>/dev/null || true
    wait "${talker_pid}" 2>/dev/null || true
  fi
  if [[ -n "${gazebo_pid}" ]]; then
    kill "${gazebo_pid}" 2>/dev/null || true
    wait "${gazebo_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

ros2 run demo_nodes_cpp talker >/tmp/clean_robot_talker.log 2>&1 &
talker_pid=$!
sleep 2
timeout 8 ros2 topic echo /chatter std_msgs/msg/String --once --no-daemon >/dev/null
kill "${talker_pid}" 2>/dev/null || true
wait "${talker_pid}" 2>/dev/null || true
talker_pid=""
echo "ROS 2 publish/subscribe check passed."

gz sim -s -r shapes.sdf >/tmp/clean_robot_gazebo.log 2>&1 &
gazebo_pid=$!
gazebo_ready=0
for _ in $(seq 1 30); do
  if gz service -l 2>/dev/null | grep -q "/world/shapes/control"; then
    gazebo_ready=1
    break
  fi
  sleep 0.5
done

if [[ "${gazebo_ready}" -ne 1 ]]; then
  echo "Gazebo did not expose the shapes world service." >&2
  tail -80 /tmp/clean_robot_gazebo.log >&2
  exit 1
fi

echo "Gazebo Harmonic headless world check passed."
