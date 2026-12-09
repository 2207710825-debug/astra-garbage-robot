#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: bash scripts/wsl_training_smoke_test.sh DATA_YAML [OUTPUT_DIR]" >&2
  exit 2
fi

source "${SCRIPT_DIR}/wsl_env.sh"

DATA_YAML="$(realpath "$1")"
OUTPUT_DIR="${2:-${HOME}/clean_robot_artifacts/train_smoke}"

python3 "${PROJECT_ROOT}/training/train_yolo_seg.py" \
  --data "${DATA_YAML}" \
  --model yolo11n-seg.pt \
  --epochs 1 \
  --imgsz 320 \
  --batch 4 \
  --workers 0 \
  --device 0 \
  --project "${OUTPUT_DIR}" \
  --name smoke

BEST_WEIGHT="${OUTPUT_DIR}/smoke/weights/best.pt"
test -s "${BEST_WEIGHT}"
python3 -c 'from ultralytics import YOLO; import sys; YOLO(sys.argv[1]); print(f"Loaded trained weight: {sys.argv[1]}")' "${BEST_WEIGHT}"
echo "Training smoke test passed: ${BEST_WEIGHT}"
