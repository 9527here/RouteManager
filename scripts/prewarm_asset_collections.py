#!/usr/bin/env python3
"""为新接入的本机模型预先生成可用的缩略图和 GLB。"""
import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from asset_library.catalog import ROOT, STATE, Catalog, read_json
from asset_library.local_collections import EXTRA_SOURCES


def prepare(asset, timeout, force=False):
    directory = STATE / "previews" / asset["id"] / asset["version"]
    command = [sys.executable, "-m", "asset_library.preview_worker", asset["path"], str(directory)]
    if asset.get("preview_root_prim"):
        command += ["--root-prim", asset["preview_root_prim"]]
    metadata = read_json(directory / "metadata.json", {})
    if force or not metadata or not all((directory / name).is_file() for name in ("thumbnail.png", "model.glb")):
        try:
            process = subprocess.run(
                command, cwd=ROOT, env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PXR_WORK_THREAD_LIMIT="3"),
                capture_output=True, text=True, timeout=timeout,
            )
        except subprocess.TimeoutExpired:
            return {"name": asset["name"], "id": asset["id"], "source": asset["source"], "error": "生成预览超时"}
        if process.returncode:
            lines = process.stdout.strip().splitlines()
            error = json.loads(lines[-1]).get("error") if lines and lines[-1].startswith("{") else "没有有效预览"
            return {"name": asset["name"], "id": asset["id"], "source": asset["source"], "error": error}
        metadata = read_json(directory / "metadata.json", {})
    return {"name": asset["name"], "id": asset["id"], "source": asset["source"], "error": next(iter(metadata.get("warnings", [])), None)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=sorted(EXTRA_SOURCES))
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--timeout", type=int, default=90)
    parser.add_argument("--force", action="store_true", help="重建缓存中的衍生预览")
    args = parser.parse_args()
    catalog = Catalog()
    catalog.refresh(include_unprepared=True)
    wanted = [a for a in catalog.assets.values() if a["source"] in EXTRA_SOURCES and (not args.source or a["source"] == args.source)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(args.workers, 4))) as pool:
        results = []
        for item in pool.map(lambda asset: prepare(asset, args.timeout, args.force), wanted):
            results.append(item)
            print(item["source"], item["name"], item["error"] or "预览已就绪", flush=True)
    name = "local-collections" if not args.source else f"local-collections-{args.source}"
    (STATE / f"{name}.json").write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
