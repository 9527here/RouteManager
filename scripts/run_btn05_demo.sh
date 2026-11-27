#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
unset PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
exec "${ISAAC_PYTHON:-$HOME/micromamba/envs/isaacsim6.0/bin/python}" -m power_eval.gui_demo "$@"
