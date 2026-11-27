#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
if [[ "${1:-}" == view && $# == 1 && -f outputs/factory_layouts/catalog.json ]]; then
    exec ./scripts/run_factory_scans.sh view kemira
fi
unset PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
case " $* " in
  *" view "*|*" --gui "*) ;;
  *) unset DISPLAY ;;
esac
exec "${ISAAC_PYTHON:-/home/jy/micromamba/envs/isaacsim6.0/bin/python}" -u -m power_eval.factory "$@"
