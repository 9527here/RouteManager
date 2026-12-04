#!/usr/bin/env python3
"""准备固定版本的浏览器依赖；模型原件保持原位。"""
import hashlib
import importlib.util
import json
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from asset_library.catalog import STATE


def main():
    missing = [name for name in ["numpy", "trimesh", "PIL", "pxr"] if importlib.util.find_spec(name) is None]
    if missing:
        raise SystemExit("系统 Python 缺少预览依赖：" + "、".join(missing) + "。请使用独立环境安装 numpy trimesh pillow usd-core，并用其 Python 启动网站。")
    manifest = json.loads((ROOT / "asset_library/vendor_manifest.json").read_text())
    for name, entry in manifest.items():
        path = STATE / "vendor" / name
        if path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == entry["sha256"]:
            continue
        with urllib.request.urlopen(entry["url"], timeout=60) as response:
            data = response.read()
        if hashlib.sha256(data).hexdigest() != entry["sha256"]:
            raise SystemExit("浏览器依赖校验失败：" + name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        print("已准备 " + name)
    print("中文资产网站依赖已就绪。")


if __name__ == "__main__":
    main()
