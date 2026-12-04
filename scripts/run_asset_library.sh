#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
# 网页与 OpenUSD 文件预览使用系统 Python，不启动第二个 Isaac 实例。
unset PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD PYTHONHOME
"${ASSET_WEB_PYTHON:-/usr/bin/python3}" scripts/setup_asset_library.py
exec "${ASSET_WEB_PYTHON:-/usr/bin/python3}" -m asset_library.server "$@"
