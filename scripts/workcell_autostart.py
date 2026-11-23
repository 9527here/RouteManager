"""桌面启动时显示工作站；保持无头服务独立于 UI。"""
import logging
import os
import sys
from pathlib import Path


def install_workcell_ui(executor, headless):
    if headless:
        return False
    root = Path(__file__).resolve().parents[1]
    scripts_dir = str(root / 'scripts')
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    try:
        from workcell_plugin import install
        output = str(root / 'outputs' / 'unified_workcell_20261103')
        os.makedirs(output, exist_ok=True)
        install(executor, output)
        logging.getLogger(__name__).info('已打开机器人与电柜／阀门工作站')
        return True
    except Exception:
        logging.getLogger(__name__).exception('工作站窗口加载失败；HTTP 服务仍可正常启动')
        return False
