#!/usr/bin/env bash
# 同机走共享内存；局域网 Agent 下载当前工位的 TCP 发现配置。
set -eo pipefail
agent_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
if [[ -z "${LIJIA_SIM_URL:-}" ]]; then
    case "${LIJIA_SCENE:-factory}" in
        factory) LIJIA_SIM_URL=http://127.0.0.1:18784 ;;
        factory-demand) LIJIA_SIM_URL=http://127.0.0.1:18794 ;;
        d3-demand) LIJIA_SIM_URL=http://10.10.10.9:18804 ;;
        3dgs) LIJIA_SIM_URL=http://127.0.0.1:18774 ;;
        *) echo "LIJIA_SCENE 可选 factory、factory-demand、d3-demand 或 3dgs。" >&2; exit 2 ;;
    esac
fi
export LIJIA_SIM_URL
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0
export PYTHONPATH="$agent_dir${PYTHONPATH:+:$PYTHONPATH}"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
connection="$(/usr/bin/python3 - <<'PY'
import os, socket
from agent_cameras import read_manifest
m = read_manifest(os.environ["LIJIA_SIM_URL"])
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    try:
        sock.bind((m["http"]["host"], 0))
        route = "shm"
    except OSError:
        route = "tcp"
print(m["ros_domain_id"], route)
PY
)"
read -r ROS_DOMAIN_ID route <<< "$connection"
export ROS_DOMAIN_ID
if [[ "$route" == tcp ]]; then
    profile_file="$(mktemp)"
    trap 'rm -f -- "$profile_file"' EXIT
    curl --noproxy '*' --max-time 10 -fsS "${LIJIA_SIM_URL%/}/sim/ros2.xml" -o "$profile_file"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$profile_file"
else
    export FASTRTPS_DEFAULT_PROFILES_FILE="$agent_dir/agent_shm.xml"
fi
if [[ "${1:-}" == -- ]]; then
    shift
    if [[ $# -eq 0 ]]; then
        echo "请在 -- 后写要启动的 Agent 命令" >&2
        exit 2
    fi
else
    set -- /usr/bin/python3 "$agent_dir/agent_cameras.py" --url "$LIJIA_SIM_URL" "$@"
fi
if [[ "$route" == shm ]]; then
    exec "$@"
fi
"$@"
