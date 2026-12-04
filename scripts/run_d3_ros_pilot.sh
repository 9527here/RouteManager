#!/usr/bin/env bash
# 在隔离 ROS 域运行 026 评测，使用 Isaac 6.2 自带的 Humble Python 绑定。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
unset DISPLAY PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV
isaac_python="${ISAAC_PYTHON:-$HOME/micromamba/envs/isaacsim6.0/bin/python}"
ros_base="$("$isaac_python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"] + "/isaacsim/exts/isaacsim.ros2.core/humble")')"
export H012_ROS_BINDINGS="$ros_base/rclpy" LD_LIBRARY_PATH="$ros_base/lib"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DISTRO=humble ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
exec "$isaac_python" -m power_eval.d3_ros_pilot "$@"
