#!/usr/bin/env bash
# 仅检查当前6.2示教依赖；不克隆旧仿真环境，不升级SDK。
set -euo pipefail
VR_CHECK_PYTHON="${XR_TEACHING_PYTHON:-$HOME/micromamba/envs/xr-robotics/bin/python}"
if [ ! -x "$VR_CHECK_PYTHON" ]; then
    echo "未找到XRoboToolkit Python，请设置 XR_TEACHING_PYTHON。" >&2
    exit 1
fi
env -u PYTHONPATH -u LD_LIBRARY_PATH "$VR_CHECK_PYTHON" -c 'import sys,xrobotoolkit_sdk; print("XRoboToolkit SDK 可导入：",sys.executable)'
if [ ! -x /opt/apps/roboticsservice/runService.sh ]; then
    echo "未找到PC Service启动器，请先安装XRoboToolkit PC Service。" >&2
    exit 1
fi
echo "PC Service启动器可用。仿真统一使用Isaac Sim 6.2；操作见 scripts/teleop/README.md。"
