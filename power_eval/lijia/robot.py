"""从一次 R4 发布包中固定整机和组件，避免共享资产热更新打断活动回合。"""

import json
import os
import shutil
import tempfile
import zipfile
from pathlib import Path

from power_eval.protocol import ROOT, atomic_json, digest


def pin(out):
    pointer = out / "robot_pin.json"
    if pointer.is_file():
        info = json.loads(pointer.read_text())
        root = out / info["folder"]
        if not all(digest(root / k) == v for k, v in info["files"].items()):
            raise ValueError("礼嘉场景的 H012 固定版本有文件改变")
        return root / "humanoid_robot.usd", info
    library = ROOT / "third_party/vla_assets/L2_仿真运行/机器人/H012_RM65"
    source = (library / "H012_整机与单右臂_Gemini305g_20261125.zip").resolve(strict=True)
    with tempfile.TemporaryDirectory(prefix="h012_pin_", dir=out) as tmp:
        temp = Path(tmp) / "robot"
        temp.mkdir()
        # 一次打开 ZIP。即使源目录在更新，整机和全部组件也来自同一次发布。
        import hashlib

        with source.open("rb") as stream:
            version = (
                hashlib.file_digest(stream, "sha256").hexdigest()
                if hasattr(hashlib, "file_digest")
                else None
            )
            if version is None:
                h = hashlib.sha256()
                for chunk in iter(lambda: stream.read(1 << 20), b""):
                    h.update(chunk)
                version = h.hexdigest()
            stream.seek(0)
            with zipfile.ZipFile(stream) as archive:
                matches = [n for n in archive.namelist() if n.endswith("/humanoid_robot.usd")]
                if len(matches) != 1:
                    raise ValueError("R4 发布包的整机入口不唯一")
                parent = Path(matches[0]).parent
                for member in archive.infolist():
                    if member.is_dir():
                        continue
                    rel = Path(member.filename).relative_to(parent)
                    if rel.name != "humanoid_robot.usd" and rel.parts[0] != "components":
                        continue
                    if rel.is_absolute() or ".." in rel.parts:
                        raise ValueError("无效组件路径")
                    dest = temp / rel
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    with archive.open(member) as src, dest.open("wb") as target:
                        shutil.copyfileobj(src, target)
        files = {
            p.relative_to(temp).as_posix(): digest(p) for p in sorted(temp.rglob("*")) if p.is_file()
        }
        where = Path("models") / ("H012_R4_" + version[:12])
        target = out / where
        target.parent.mkdir(exist_ok=True)
        if not target.exists():
            os.replace(temp, target)
        if not all(digest(target / k) == v for k, v in files.items()):
            raise ValueError("已有快照与发布包不符")
        record = {
            "archive": str(source),
            "archive_sha256": version,
            "folder": where.as_posix(),
            "files": files,
        }
        atomic_json(pointer, record)
    return target / "humanoid_robot.usd", record
