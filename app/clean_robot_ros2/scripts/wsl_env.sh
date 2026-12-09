#!/usr/bin/env bash

# Source this file from WSL Ubuntu 24.04 before building or running the project.
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy was not found at /opt/ros/jazzy" >&2
  return 1 2>/dev/null || exit 1
fi

source /opt/ros/jazzy/setup.bash

# Fast DDS discovery did not work reliably in this WSL instance. Cyclone DDS
# has been verified with two independent ROS 2 processes.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-44}"

_clean_robot_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CLEAN_ROBOT_ROOT="$(dirname "${_clean_robot_script_dir}")"
export CLEAN_ROBOT_ROS2_WS="${CLEAN_ROBOT_ROOT}/ros2_ws"
export CLEAN_ROBOT_BUILD_ROOT="${HOME}/clean_robot_build"
export CLEAN_ROBOT_VENV="${HOME}/.venvs/clean_robot"

if [[ -f "${CLEAN_ROBOT_BUILD_ROOT}/install/setup.bash" ]]; then
  source "${CLEAN_ROBOT_BUILD_ROOT}/install/setup.bash"
fi

if [[ -f "${CLEAN_ROBOT_VENV}/bin/activate" ]]; then
  source "${CLEAN_ROBOT_VENV}/bin/activate"
fi

export PYTHONPATH="${CLEAN_ROBOT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

unset _clean_robot_script_dir
