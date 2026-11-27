#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
source /opt/ros/humble/setup.bash
set -u
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$project_dir/power_eval/unified/fastdds.xml}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
command_name="${1:-}"
case "$command_name" in
    accept_btn05|check_sensors|check_controls) shift ;;
    *) echo "用法：$0 {accept_btn05|check_sensors|check_controls} --interfaces <实例目录>/interfaces.json --output <输出路径>" >&2; exit 2 ;;
esac
exec /usr/bin/python3 -u -m "power_eval.unified.$command_name" "$@"
