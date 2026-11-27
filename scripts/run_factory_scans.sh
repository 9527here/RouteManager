#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
case "${1:-view}" in
  view)
    if [[ $# -gt 0 ]]; then shift; fi
    if [[ $# == 0 ]]; then set -- kemira; fi
    exec /usr/bin/python3 -m power_eval.factory_scans.viewer_control "$@" ;;
  viewer)
    unset PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
    exec "${ISAAC_PYTHON:-/home/jy/micromamba/envs/isaacsim6.0/bin/python}" -u -m power_eval.factory_scans.viewer ;;
  build) shift; export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 MKL_NUM_THREADS=1; exec /usr/bin/python3 -um power_eval.factory_scans.asset_layout all "$@" ;;
  reference)
    shift
    if [[ $# == 0 ]]; then
      mapfile -t selected < <(/usr/bin/python3 -c 'from power_eval.factory_scans.sources import SITES; print(*SITES,sep="\n")')
      set -- "${selected[@]}"
    fi
    /usr/bin/python3 -m power_eval.factory_scans.reference "$@"
    unset DISPLAY PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
    for site in "$@"; do "${ISAAC_PYTHON:-/home/jy/micromamba/envs/isaacsim6.0/bin/python}" -um power_eval.factory_scans.render "$site" reference; done ;;
  list)
    exec /usr/bin/python3 -c 'from power_eval.factory_scans.designs import LABELS; print("\n".join(f"{k}  {v}" for k,v in LABELS.items()))' ;;
  *) echo '用法：run_factory_scans.sh list | build [场景标识] | reference [采集标识] | view <场景标识> [editable|reference] [overview|aisle|cabinets]' >&2; exit 2 ;;
esac
