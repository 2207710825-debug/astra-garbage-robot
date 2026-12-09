#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/wsl_env.sh"

launch_pid=""
dataset_root="${1:-$(mktemp -d /tmp/clean_robot_sim_dataset.XXXXXX)}"
mkdir -p "${dataset_root}"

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

setsid ros2 launch cleaning_simulation restaurant.launch.py \
  >/tmp/clean_robot_dataset_world.log 2>&1 &
launch_pid=$!

for _ in $(seq 1 60); do
  if ros2 topic list --no-daemon --spin-time 1 2>/dev/null \
      | grep -qx "/camera/image"; then
    break
  fi
  sleep 0.5
done

ros2 run cleaning_perception sim_dataset_generator \
  --samples 12 \
  --seed 7 \
  --output "${dataset_root}"

python - "${dataset_root}" <<'PY'
import sys
from pathlib import Path

import yaml

root = Path(sys.argv[1])
images = sorted(root.glob("images/*/*.jpg"))
labels = sorted(root.glob("labels/*/*.txt"))
assert len(images) == 12, len(images)
assert len(labels) == 12, len(labels)
assert (root / "data.yaml").is_file()
config = yaml.safe_load((root / "data.yaml").read_text(encoding="utf-8"))
assert config["names"][0] == "floor_trash"
for label_path in labels:
    values = label_path.read_text(encoding="utf-8").split()
    assert values[0] == "0"
    coordinates = [float(value) for value in values[1:]]
    assert len(coordinates) >= 6 and len(coordinates) % 2 == 0
    assert all(0.0 <= value <= 1.0 for value in coordinates)
print(f"Synthetic dataset check passed: {len(images)} images and labels")
PY
