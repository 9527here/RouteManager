#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
isaac_python="${ISAAC_PYTHON:-/home/jy/micromamba/envs/isaacsim6.0/bin/python}"
unset DISPLAY PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
export PYTHONUNBUFFERED=1
cd "$project_dir"
task_deps="$project_dir/outputs/dependencies/humanoid_valve_py312"
if ! "$isaac_python" -c 'import sys;sys.path.insert(0,sys.argv[1]);import greenlet;assert greenlet.__version__=="3.2.4"' "$task_deps"; then
    "$isaac_python" -m pip install --no-deps --only-binary=:all: --target "$task_deps" -r scripts/requirements-humanoid-valve.txt
fi
exec "$isaac_python" scripts/collect_humanoid_valve_isaaclab.py "$@"
