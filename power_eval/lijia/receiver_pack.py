"""给当前实际分发的场景 ZIP 配套收件方演示，保留原包及其内的编辑。"""

import os
import shutil
import tempfile
import zipfile
from pathlib import Path

from power_eval.protocol import atomic_json, atomic_text, digest

from . import DIRECTORY
from .package import NAME

SOURCE = Path(__file__).with_name("receiver")
EXTRAS = ("demo.py", "收包演示.md")
FULL_NAME = NAME + "_含Demo.zip"
ADDON_NAME = "礼嘉收包Demo_补充.zip"


def publish(base=DIRECTORY):
    base = base.resolve()
    source = base / (NAME + ".zip")
    identity = digest(source)
    output = base / "收包演示"
    output.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".receiver-", dir=output) as temp:
        staging = Path(temp)
        full = staging / FULL_NAME
        shutil.copyfile(source, full)
        if digest(full) != identity:
            raise ValueError("复制期间场景包发生变化，请从同一版 ZIP 重新生成")
        with zipfile.ZipFile(full, "a", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            originals = {p.filename: (p.CRC, p.file_size) for p in z.infolist()}
            for required in (
                "run.sh",
                "scene/layout.json",
                "scene/lijia_h012.usda",
                "scripts/run_unified_client.sh",
            ):
                if NAME + "/" + required not in originals:
                    raise ValueError(f"场景包缺少 {required}")
            for name in EXTRAS:
                target = NAME + "/" + name
                if target in originals:
                    raise ValueError(f"场景包已经包含 {target}，请核对现有版本")
                z.write(SOURCE / name, target)
        addon = staging / ADDON_NAME
        with zipfile.ZipFile(addon, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            for name in EXTRAS:
                z.write(SOURCE / name, name)
        for archive, prefix in ((full, NAME + "/"), (addon, "")):
            with zipfile.ZipFile(archive) as z:
                if z.testzip() is not None:
                    raise ValueError("压缩包 CRC 错误")
                if not all(z.read(prefix + n) == (SOURCE / n).read_bytes() for n in EXTRAS):
                    raise ValueError("归档脚本或使用说明与源码不一致")
                if archive == full and any(
                    (z.getinfo(n).CRC, z.getinfo(n).file_size) != metadata
                    for n, metadata in originals.items()
                ):
                    raise ValueError("演示包中的原场景条目发生了变化")
        files = {p.name: {"bytes": p.stat().st_size, "sha256": digest(p)} for p in (full, addon)}
        if digest(source) != identity:
            raise ValueError("检查期间原场景包发生变化，请重新打包")
        for path in (full, addon):
            os.replace(path, output / path.name)
        for name in EXTRAS:
            shutil.copy2(SOURCE / name, output / name)
        atomic_text(
            output / "SHA256SUMS",
            "".join(f"{meta['sha256']}  {name}\n" for name, meta in files.items()),
        )
        atomic_json(
            output / "distribution.json",
            {
                "source_archive": source.name,
                "source_sha256": identity,
                "source_bytes": source.stat().st_size,
                "scene_root": NAME,
                "distributions": files,
            },
        )
    return output


if __name__ == "__main__":
    print(publish())
