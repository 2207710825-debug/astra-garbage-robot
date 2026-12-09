#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(dirname "${script_dir}")"
venv_path="${HOME}/.venvs/clean_robot"

mkdir -p "$(dirname "${venv_path}")"
if [[ ! -x "${venv_path}/bin/python" ]]; then
  python3 -m venv --system-site-packages "${venv_path}"
fi

source "${venv_path}/bin/activate"
python -m pip install --upgrade pip
python -m pip install -r "${project_root}/requirements-wsl.txt"
python -m pip check

python - <<'PY'
import torch
import ultralytics

print(f"torch={torch.__version__}")
print(f"ultralytics={ultralytics.__version__}")
print(f"cuda_available={torch.cuda.is_available()}")
if not torch.cuda.is_available():
    raise SystemExit("CUDA is not available")

value = torch.tensor([2.0, 3.0], device="cuda")
print(f"cuda_device={torch.cuda.get_device_name(0)}")
print(f"cuda_result={float((value * value).sum().cpu())}")
PY
