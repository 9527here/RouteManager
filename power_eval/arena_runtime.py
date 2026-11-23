"""在评测目录内准备固定提交，只引入本任务用到的 Arena 评分组件。"""
import hashlib
import os
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

from .protocol import ARENA_REV, ROOT

ARCHIVE_SHA = "498a41def00875380b300af0fe0ef1f6362961d2c2b2dbc97126f757aaa81444"


def prepare():
    base = ROOT / "outputs/dependencies"
    base.mkdir(parents=True, exist_ok=True)
    target = base / f"IsaacLab-Arena-{ARENA_REV}"
    if not (target / ".source-sha256").is_file():
        with tempfile.TemporaryDirectory(dir=base) as scratch:
            scratch = Path(scratch)
            url = f"https://codeload.github.com/isaac-sim/IsaacLab-Arena/tar.gz/{ARENA_REV}"
            with urllib.request.urlopen(url, timeout=60) as response:
                data = response.read()
            if hashlib.sha256(data).hexdigest() != ARCHIVE_SHA:
                raise RuntimeError("Arena 下载内容与锁定源码哈希不符")
            archive = scratch / "arena.tar.gz"
            archive.write_bytes(data)
            with tarfile.open(archive) as tar:
                tar.extractall(scratch, filter="data")
            source = scratch / target.name
            (source / ".source-sha256").write_text(ARCHIVE_SHA)
            try:
                source.rename(target)
            except OSError:
                if not (target / ".source-sha256").is_file():
                    raise
    if (target / ".source-sha256").read_text().strip() != ARCHIVE_SHA:
        raise RuntimeError("本机 Arena 缓存与评测协议不一致")
    if str(target) not in sys.path:
        sys.path.insert(0, os.fspath(target))
    return target
