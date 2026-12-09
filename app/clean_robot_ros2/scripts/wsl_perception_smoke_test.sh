#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

perception_backend="${PERCEPTION_BACKEND:-color}"
model_path="${MODEL_PATH:-}"
model_confidence="${MODEL_CONFIDENCE:-0.25}"
model_device="${MODEL_DEVICE:-}"
launch_arguments=(
  "perception_backend:=${perception_backend}"
  "model_confidence:=${model_confidence}"
)
if [[ -n "${model_path}" ]]; then
  launch_arguments+=("model_path:=${model_path}")
fi
if [[ -n "${model_device}" ]]; then
  launch_arguments+=("model_device:=${model_device}")
fi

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

setsid ros2 launch cleaning_perception perception_demo.launch.py \
  "${launch_arguments[@]}" \
  >/tmp/clean_robot_perception.log 2>&1 &
launch_pid=$!

target_ready=0
for _ in $(seq 1 100); do
  if ros2 topic list --no-daemon --spin-time 1 2>/dev/null \
      | grep -qx "/cleaning/target"; then
    if timeout 3 ros2 topic echo /cleaning/target \
        cleaning_interfaces/msg/CleaningTarget --once --no-daemon \
        >/tmp/clean_robot_target.yaml 2>/dev/null; then
      target_ready=1
      break
    fi
  fi
  sleep 0.5
done

if [[ "${target_ready}" -ne 1 ]]; then
  echo "No CleaningTarget was published." >&2
  tail -240 /tmp/clean_robot_perception.log >&2
  exit 1
fi

python - /tmp/clean_robot_target.yaml <<'PY'
import sys
from pathlib import Path

import yaml

text = Path(sys.argv[1]).read_text(encoding="utf-8").replace("\n---\n", "\n")
target = yaml.safe_load(text)
assert target["class_name"] == "floor_trash", target
assert target["task_type"] == 0, target
assert target["has_3d_pose"] is True, target
assert target["header"]["frame_id"] == "camera_optical_frame", target
depth = float(target["pose"]["position"]["z"])
assert 0.5 < depth < 3.0, target
assert int(target["roi"]["width"]) > 0, target
assert int(target["roi"]["height"]) > 0, target
print(
    "RGB-D target check passed: "
    f"class={target['class_name']}, depth={depth:.3f} m, "
    f"roi={target['roi']['width']}x{target['roi']['height']}"
)
PY

timeout 10 ros2 topic echo /cleaning/debug_image sensor_msgs/msg/Image \
  --once --no-daemon --field encoding | grep -q "bgr8"
