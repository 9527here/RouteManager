#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
if [[ $# == 0 ]]; then set -- status; fi
case "$1" in
  build) exec env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 /usr/bin/python3 -um power_eval.lijia.scene ;;
  start|status|stop|accept|controls|sensors) exec /usr/bin/python3 -um power_eval.lijia.manage "$@" ;;
  serve) shift; exec ./scripts/run_unified_sim.sh --scene "$project_dir/outputs/lijia_3dgs_eval/lijia_h012.usda" --layout "$project_dir/outputs/lijia_3dgs_eval/layout.json" --domain 177 --port 18774 "$@" ;;
  verify) exec env OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -um power_eval.lijia.verify ;;
  view) exec /usr/bin/python3 -c 'from urllib.request import Request,urlopen; print(urlopen(Request("http://127.0.0.1:18768/api/lijia-3dgs/open",data=b"{}",headers={"Content-Type":"application/json"})).read().decode())' ;;
  *) echo "用法：run_lijia_3dgs.sh build | start | status | view | accept | sensors | controls | stop | serve [启动参数]" >&2; exit 2 ;;
esac
