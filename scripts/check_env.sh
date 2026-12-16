#!/usr/bin/env bash
# Guard against conda/venv Python leaking into the ROS 2 Humble build.
# Source this before build/test.
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  echo "检测到 conda 环境：${CONDA_PREFIX}" >&2
  echo "请先执行：conda deactivate" >&2
  exit 1
fi

python_path="$(command -v python3 || true)"
if [[ "$python_path" != "/usr/bin/python3" ]]; then
  echo "当前 python3 不是系统 Python：${python_path:-未找到}" >&2
  echo "请退出 conda/虚拟环境，或把 /usr/bin 放到 PATH 前面。" >&2
  exit 1
fi

if ! /usr/bin/python3 -c 'import sys; raise SystemExit(0 if sys.version_info[:2] == (3, 10) else 1)'; then
  echo "需要系统 Python 3.10（ROS 2 Humble），当前：$(/usr/bin/python3 --version)" >&2
  exit 1
fi
