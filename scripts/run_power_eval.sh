#!/usr/bin/env bash
# 独立评测进程复用本机 6.2，不把系统 ROS Python 路径带入 Kit。
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
isaac_python="${ISAAC_PYTHON:-/home/jy/micromamba/envs/isaacsim6.0/bin/python}"
unset LD_LIBRARY_PATH PYTHONPATH VIRTUAL_ENV
if [[ "${1:-}" != "serve" ]]; then
    unset DISPLAY
fi
export PYTHONUNBUFFERED=1
cd "$project_dir"
exec "$isaac_python" -m power_eval "$@"
