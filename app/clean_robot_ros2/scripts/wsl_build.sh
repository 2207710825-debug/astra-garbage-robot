#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

mkdir -p "${CLEAN_ROBOT_BUILD_ROOT}"

colcon --log-base "${CLEAN_ROBOT_BUILD_ROOT}/log" build \
  --base-paths "${CLEAN_ROBOT_ROS2_WS}/src" \
  --build-base "${CLEAN_ROBOT_BUILD_ROOT}/build" \
  --install-base "${CLEAN_ROBOT_BUILD_ROOT}/install" \
  --merge-install \
  --event-handlers console_direct+

source "${CLEAN_ROBOT_BUILD_ROOT}/install/setup.bash"
ros2 interface show cleaning_interfaces/msg/CleaningTarget >/dev/null
echo "WSL ROS 2 build and CleaningTarget interface check passed."
