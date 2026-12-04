#!/usr/bin/env python3
"""从已登记的 NVIDIA 修订下载 USD，并在预览通过后加入本机资产库。"""
import argparse
import concurrent.futures
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from asset_library.catalog import LIBRARY, SIMREADY_INTAKE, STATE, version_key
from asset_library.simready_index import records

REPO = "nvidia/simready-assets"
HUB = "https://huggingface.co"
CANDIDATES = ROOT / "asset_library/sources/nvidia-industrial-20261202.json"


def request(url):
    return urllib.request.urlopen(url, timeout=40)


def inspect(row, max_bytes):
    ident = row["asset"]
    revision = urllib.parse.urlsplit(row["package_url"]).path.split("/")[-3]
    if not re.fullmatch(r"[a-zA-Z0-9_]+", ident) or not re.fullmatch(r"[a-f0-9]{40}", revision):
        raise ValueError("无效的官方资产登记")
    base = f"{HUB}/datasets/{REPO}/resolve/{revision}/"
    with request(base + ident + "/com.nvidia.simready.packaging.json") as response:
        package = json.load(response)
    if package.get("license") != "CC-BY-4.0":
        raise ValueError(f"许可证未核实：{package.get('license')}")
    url = f"{HUB}/api/datasets/{REPO}/tree/{revision}/{ident}?recursive=true"
    listing = []
    while url:
        with request(url) as response:
            listing.extend(json.load(response))
            next_link = re.search(r'<([^>]+)>;\s*rel="next"', response.headers.get("Link", ""))
        url = next_link[1] if next_link else None
    prefix = ident + "/simready_usd/"
    files = [x for x in listing if x["type"] == "file" and x["path"].startswith(prefix)]
    size = sum(x["size"] for x in files)
    if not files or size > max_bytes:
        raise ValueError(f"运行包 {size / 1e6:.1f} MB，超出本批入库预算或缺失")
    entries = [x["path"] for x in files if Path(x["path"]).parent.as_posix() == prefix.rstrip("/")
               and Path(x["path"]).suffix in {".usd", ".usda", ".usdc"}]
    if len(entries) != 1:
        raise ValueError(f"需唯一的根 USD，实际 {len(entries)} 项")
    return dict(row, revision=revision, package=package, base=base, files=files,
                entry=entries[0].removeprefix(ident + "/"), package_bytes=size)


def fetch_file(plan, descriptor, folder):
    relative = Path(descriptor["path"].removeprefix(plan["asset"] + "/"))
    target = folder / relative
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError("官方目录包含无效的相对路径")
    expected = descriptor["size"]
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.is_file() or target.stat().st_size != expected:
        for attempt in range(3):
            try:
                with request(plan["base"] + urllib.parse.quote(descriptor["path"])) as src, tempfile.NamedTemporaryFile(
                        dir=target.parent, delete=False) as dst:
                    temporary = Path(dst.name)
                    try:
                        for chunk in iter(lambda: src.read(1024 * 1024), b""):
                            dst.write(chunk)
                        dst.flush()
                        if temporary.stat().st_size != expected:
                            raise OSError("下载长度与目录记录不符")
                        temporary.replace(target)
                    finally:
                        temporary.unlink(missing_ok=True)
                break
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(1 + attempt)
    digest = sha256_file(target)
    upstream_sha = (descriptor.get("lfs") or {}).get("oid")
    if upstream_sha and len(upstream_sha) == 64 and digest != upstream_sha:
        raise ValueError(f"SHA-256 校验失败：{relative}")
    return dict(path=relative.as_posix(), sha256=digest, bytes=expected)


def sha256_file(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def write_json(path, value):
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    Path(stream.name).replace(path)


def publish(plan, library, network, preview_lock):
    from PIL import Image
    folder = library / SIMREADY_INTAKE / plan["asset"] / plan["revision"]
    folder.mkdir(parents=True, exist_ok=True)
    futures = [network.submit(fetch_file, plan, file, folder) for file in plan["files"]]
    files = [job.result() for job in futures]
    write_json(folder / "com.nvidia.simready.packaging.json", plan["package"])
    entry = (folder / plan["entry"]).resolve()
    asset_id = hashlib.sha256(str(entry).encode()).hexdigest()[:20]
    preview_dir = STATE / "previews" / asset_id / version_key(entry)
    preview_dir.mkdir(parents=True, exist_ok=True)
    with preview_lock:
        from pxr import Usd, UsdUtils
        stage = Usd.Stage.Open(str(entry))
        if not stage or not stage.GetDefaultPrim() or stage.GetCompositionErrors():
            raise ValueError("根 USD 无默认物体，或有未解析的组合引用")
        layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(entry))
        if unresolved:
            raise ValueError(f"运行包缺少依赖：{unresolved[0]}")
        check = dict(default_prim=str(stage.GetDefaultPrim().GetPath()), layers=len(layers), external_assets=len(assets))
        del stage, layers, assets
        started = time.monotonic()
        log_path = preview_dir / "intake.log"
        timing = preview_dir / "resource.txt"
        with log_path.open("w") as log:
            env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PXR_WORK_THREAD_LIMIT="4")
            proc = subprocess.run(
                ["/usr/bin/time", "-f", "%e %U %S %M", "-o", str(timing), sys.executable,
                 "-m", "asset_library.preview_worker", str(entry), str(preview_dir)],
                cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=180,
            )
        elapsed = time.monotonic() - started
        if proc.returncode:
            raise ValueError(f"预览进程失败，见 {log_path}")
        metadata = json.loads((preview_dir / "metadata.json").read_text())
        if metadata.get("warnings"):
            raise ValueError(f"USD 组合有未解析引用：{metadata['warnings'][0]}")
        with (preview_dir / "model.glb").open("rb") as model:
            if model.read(4) != b"glTF":
                raise ValueError("网页预览模型无效")
        with Image.open(preview_dir / "thumbnail.png") as image:
            if image.width < 100 or image.height < 100 or all(low == high for low, high in image.convert("RGB").getextrema()):
                raise ValueError("实物缩略图为空或尺寸无效")
        wall, user, system, rss = map(float, timing.read_text().splitlines()[-1].split())
    evidence = dict(
        name=plan["name"], category=plan["category"], asset=plan["asset"], revision=plan["revision"],
        source_url=plan["package_url"].replace("/resolve/", "/blob/"),
        publisher="NVIDIA", license="CC-BY-4.0", license_url="https://creativecommons.org/licenses/by/4.0/",
        package_id=plan["package"]["package_id"], entry=plan["entry"], files=files, dependency_check=check,
        preview=dict(seconds=elapsed, cpu_seconds=user + system, peak_rss_kib=rss, wall_seconds=wall,
                     triangles=metadata["triangle_count"], joints=metadata["joint_count"],
                     dimensions_m=metadata["dimensions_m"], thumbnail_bytes=(preview_dir / "thumbnail.png").stat().st_size,
                     glb_bytes=(preview_dir / "model.glb").stat().st_size),
    )
    write_json(folder / "asset-library.json", evidence)
    return dict(asset=plan["asset"], name=plan["name"], asset_id=asset_id, package_bytes=plan["package_bytes"],
                path=str(entry), preview_dir=str(preview_dir), **evidence["preview"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--max-package-mb", type=int, default=240)
    parser.add_argument("--max-total-mb", type=int, default=2700)
    parser.add_argument("--asset", help="仅获取已登记的指定在线资源 ID")
    args = parser.parse_args()
    library = LIBRARY.resolve(strict=True)
    (library / SIMREADY_INTAKE).mkdir(parents=True, exist_ok=True)
    if args.asset:
        return acquire_one(args.asset, library, args.max_package_mb)
    rows = json.loads(CANDIDATES.read_text())
    accepted, skipped = [], []
    with concurrent.futures.ThreadPoolExecutor(max_workers=10) as pool:
        tasks = [pool.submit(inspect, row, args.max_package_mb * 1_000_000) for row in rows]
        budget = args.max_total_mb * 1_000_000
        for row, job in zip(rows, tasks):
            try:
                plan = job.result()
                if plan["package_bytes"] > budget:
                    raise ValueError("达到本轮下载总量上限")
                budget -= plan["package_bytes"]
                accepted.append(plan)
                print(f"候选 {row['name']} {plan['package_bytes'] / 1e6:.1f} MB", flush=True)
            except Exception as exc:
                skipped.append(dict(asset=row["asset"], name=row["name"], reason=str(exc)))
                print(f"略过 {row['name']}：{exc}", flush=True)
    import threading
    preview_lock = threading.Lock()
    completed = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=16) as network, concurrent.futures.ThreadPoolExecutor(max_workers=5) as packages:
        tasks = {packages.submit(publish, plan, library, network, preview_lock): plan for plan in accepted}
        for task in concurrent.futures.as_completed(tasks):
            plan = tasks[task]
            try:
                result = task.result()
                completed.append(result)
                print(f"已入库 {result['name']} · {result['seconds']:.2f} 秒 · {result['triangles']} 面", flush=True)
            except Exception as exc:
                skipped.append(dict(asset=plan["asset"], name=plan["name"], reason=str(exc)))
                print(f"未入库 {plan['name']}：{exc}", flush=True)
    write_json(STATE / "nvidia-industrial-20261202-intake.json", dict(completed=completed, skipped=skipped))
    print(f"完成 {len(completed)} 项，略过 {len(skipped)} 项", flush=True)


def acquire_one(ident, library, max_package_mb):
    import threading
    from asset_library.catalog import chinese_name, classify
    row = next((record for record in records() if record["id"] == ident), None)
    if not row:
        raise ValueError("未找到指定的官方资产")
    asset = row["slug"]
    plan = inspect(dict(asset=asset, name=chinese_name(asset), category=classify(asset),
                        package_url=row["package_url"]), max_package_mb * 1_000_000)
    if plan["revision"] != row["revision"] or Path(plan["entry"]).name != row["filename"]:
        raise ValueError("模型入口与官方索引不一致")
    with concurrent.futures.ThreadPoolExecutor(max_workers=5) as network:
        result = publish(plan, library, network, threading.Lock())
    print(json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        print(json.dumps({"error": str(error)}, ensure_ascii=False), flush=True)
        raise SystemExit(1)
