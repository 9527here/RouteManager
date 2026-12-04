#!/usr/bin/env python3
"""用 NVIDIA 已登记的目录及对应的官方静态渲染刷新轻量索引。"""
import argparse
import json
import sys
import tempfile
from pathlib import Path
from urllib.request import urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from asset_library.simready_index import INDEX, MEDIA_ROOT, REGISTRATIONS, build_index


def source(path, url):
    if path:
        return path.read_text(encoding="utf-8")
    with urlopen(url, timeout=45) as response:
        return response.read().decode("utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--registrations", type=Path)
    parser.add_argument("--media", type=Path)
    args = parser.parse_args()
    manifest = json.loads(source(args.media, MEDIA_ROOT + "/manifest.json"))
    rows = build_index(source(args.registrations, REGISTRATIONS), manifest)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=INDEX.parent, delete=False) as stream:
        for row in rows:
            stream.write(json.dumps(row, separators=(",", ":")) + "\n")
    Path(stream.name).replace(INDEX)
    print(f"已登记 {len(rows)} 项，每项关联同版本的官方缩略图")
