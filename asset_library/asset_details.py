"""按需读取本机 USD 或同版本的 NVIDIA 官方规格。"""
import concurrent.futures
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from urllib.parse import unquote
from pathlib import Path

from .catalog import ROOT
from .simready_index import parts

NVIDIA_SEARCH = "https://nvidia-simready-central.hf.space/search_hybrid"


def typed_number(value):
    return value if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def parse_indexed_details(result, expected):
    source = None
    for hit in result.get("hits", []):
        candidate = hit.get("source", {})
        url = candidate.get("path", "").replace("hf://", "https://", 1).replace("/resolve/", "/blob/", 1)
        if unquote(url) == unquote(expected):
            source = candidate
            break
    if source is None:
        return {"origin": "online_missing"}
    properties = {row["name"]: row for row in source.get("usd_properties", []) if isinstance(row.get("name"), str)}

    def prop(key):
        return properties.get("simready_metadata_" + key, {}).get("value")

    def numeric_property(key):
        return typed_number(properties.get("simready_metadata_" + key, {}).get("value_numeric"))

    bounds = source.get("usd_dimensions") or {}
    dimensions = [typed_number(bounds.get("scaled_bbox_dimension_" + axis)) for axis in "xyz"]
    features = {}
    for name, raw in sorted(properties.items()):
        prefix = "simready_metadata_validation__validated_features__"
        if not isinstance(name, str) or not name.startswith(prefix) or not name.endswith("__passed"):
            continue
        date, _, feature = name[len(prefix):-len("__passed")].partition("__")
        value = str(raw.get("value")).lower()
        if feature and value in {"true", "false"}:
            features[feature] = {"name": feature, "date": date, "passed": value == "true"}
    engines = sorted(name.removeprefix("simready_metadata_Variants__Physics__").split("__", 1)[0]
                     for name in properties if isinstance(name, str)
                     and name.startswith("simready_metadata_Variants__Physics__") and name.endswith("__variantSetName"))
    return {
        "origin": "nvidia_index",
        "dimensions_m": dimensions if all(value is not None for value in dimensions) else None,
        "units": {"meters": typed_number(bounds.get("scene_mpu")), "up_axis": bounds.get("scene_up_axis")},
        "entry_bytes": typed_number(source.get("size")),
        "counts": {"faces": typed_number(properties.get("__polygon_count", {}).get("value_numeric")) or None},
        "simready": {
            "profile": prop("validation__profile"), "profile_version": prop("validation__profile_version"),
            "category": prop("category"), "asset_type": prop("asset_type"), "qcode": prop("qcode"),
            "mass_kg": numeric_property("mass"), "rigid_bodies": numeric_property("rigid_body_count"),
            "author": prop("author"), "generated": prop("usd_date_generated"), "engines": engines,
            "features": sorted(features.values(), key=lambda row: row["name"]),
        },
    }


def search_official(asset):
    request = urllib.request.Request(
        NVIDIA_SEARCH, data=json.dumps({
            "file_name": asset["filename"], "limit": 8, "return_metadata": True,
            "return_usd_properties": True, "return_usd_dimensions": True,
        }).encode(), headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(request, timeout=7) as response:
        return parse_indexed_details(json.loads(response.read(6 * 1024 * 1024)), asset["source_url"])


def read_official_usd(asset):
    url = asset["source_url"].replace("/blob/", "/resolve/", 1)
    limit = 8 * 1024 * 1024
    with urllib.request.urlopen(url, timeout=8) as response:
        content = response.read(limit + 1)
    if len(content) > limit:
        raise ValueError("原始入口层超出在线读取上限")
    with tempfile.TemporaryDirectory(prefix="routemanager-asset-entry-") as temporary:
        path = Path(temporary) / Path(asset["filename"]).name
        path.write_bytes(content)
        return checked_subprocess([str(path), "--entry-layer-only"], timeout=5)


def online_details(asset):
    if parts(asset["source_url"], "blob") is None:
        raise ValueError("缺少可核对的 NVIDIA 固定版本链接")
    try:
        result = search_official(asset)
        if result["origin"] == "nvidia_index":
            return result
    except (OSError, ValueError):
        pass
    return read_official_usd(asset)


def local_details(asset):
    args = [asset["path"]]
    if asset.get("preview_root_prim"):
        args.extend(["--root", asset["preview_root_prim"]])
    return checked_subprocess(args, timeout=25)


def checked_subprocess(args, timeout):
    command = [os.environ.get("ASSET_PREVIEW_PYTHON", sys.executable), "-m", "asset_library.usd_details", *args]
    environment = dict(os.environ, OPENBLAS_NUM_THREADS="1", PXR_WORK_THREAD_LIMIT="4")
    for name in ("PYTHONPATH", "LD_LIBRARY_PATH", "LD_PRELOAD", "PYTHONHOME"):
        environment.pop(name, None)
    result = subprocess.run(command, cwd=ROOT, env=environment, capture_output=True, text=True, timeout=timeout)
    if not result.stdout.strip():
        raise ValueError("独立 OpenUSD 检查进程未返回结果")
    details = json.loads(result.stdout.strip().splitlines()[-1])
    if result.returncode:
        raise ValueError(details.get("error", "OpenUSD 检查失败"))
    return details


class DetailJobs:
    """详情只在打开参数页时读取，复用同一资产近期结果。"""

    def __init__(self):
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=2, thread_name_prefix="asset-parameters")
        self.lock = threading.Lock()
        self.jobs = {}

    def status(self, asset):
        key = (asset["id"], asset["version"])
        now = time.monotonic()
        with self.lock:
            ticket = self.jobs.get(key)
            freshness = 15 if ticket and ticket[1].done() and ticket[1].result()["state"] == "error" else 300
            if not ticket or (ticket[1].done() and now - ticket[0] > freshness):
                ticket = (now, self.pool.submit(self.read, asset))
                self.jobs[key] = ticket
                self.jobs = {k: entry for k, entry in self.jobs.items() if now - entry[0] <= 300 or not entry[1].done()}
        future = ticket[1]
        return future.result() if future.done() else {"state": "loading"}

    @staticmethod
    def read(asset):
        try:
            details = online_details(asset) if asset["availability"] == "online" else local_details(asset)
            return {"state": "ready", "details": details}
        except subprocess.TimeoutExpired:
            return {"state": "error", "error": "模型参数读取超过 25 秒"}
        except (OSError, ValueError):
            message = "NVIDIA 官方参数暂不可达" if asset["availability"] == "online" else "原始模型暂无法读取参数"
            return {"state": "error", "error": message}
