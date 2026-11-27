#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
unset PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
if [[ " $* " == *" --gui "* ]]; then
    : "${DISPLAY:?打开 Isaac Sim 窗口需要桌面的 DISPLAY}"
else
    unset DISPLAY
fi
sim_python="${ISAAC_PYTHON:-$HOME/micromamba/envs/isaacsim6.0/bin/python}"
ros_base="$("$sim_python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"] + "/isaacsim/exts/isaacsim.ros2.core/humble")')"
export LD_LIBRARY_PATH="$ros_base/lib"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DISTRO=humble PYTHONUNBUFFERED=1
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$project_dir/power_eval/unified/fastdds.xml}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-174}"
export H012_ROS_BINDINGS="$ros_base/rclpy"
exec "$sim_python" -m power_eval.unified "$@"
