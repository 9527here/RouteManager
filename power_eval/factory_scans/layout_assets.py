"""独立车间的资产源。只取有明确 USD 入口的设备和标准建筑构件。"""

import hashlib
import json
import os
import time
from concurrent.futures import ThreadPoolExecutor

import requests
from pxr import Usd, UsdGeom

from power_eval.factory.process_bay import SIMREADY_REVISION, _visual_layer
from power_eval.protocol import ROOT, atomic_json, digest
from scripts.nvidia_factory_assets import ASSETS

from .designs import LAYOUTS
from .sources import POWER

LIBRARY = LAYOUTS / "library"
ARM = ROOT / "third_party/vla_assets/L2_仿真运行/机器人/H012_RM65/当前版本/rm65_right_arm_gripper.usd"
HANDLING = ("vehicle_forklift_orange_a01", "palletJack_lowProfile_a01")


def entry(file):
    source = Usd.Stage.Open(str(file.resolve(strict=True)))
    root = source.GetDefaultPrim()
    if not root:
        raise ValueError(f"缺少资产根 {file}")
    bounds = UsdGeom.BBoxCache(0, ["default", "render"]).ComputeWorldBound(root).ComputeAlignedRange()
    return {
        "path": str(file.resolve()),
        "root": str(root.GetPath()),
        "sha256": digest(file),
        "bounds": [list(bounds.GetMin()), list(bounds.GetMax())],
    }


def fetch_package(cache, name):
    repo = "nvidia/simready-assets"
    api = f"https://huggingface.co/api/datasets/{repo}/tree/{SIMREADY_REVISION}/{name}?recursive=true&limit=100"
    files = []
    while api:
        r = requests.get(api, timeout=30)
        r.raise_for_status()
        files.extend(
            x
            for x in r.json()
            if x["type"] == "file"
            and "/.thumbs/" not in x["path"]
            and ("/simready_usd/" in x["path"] or x["path"].endswith("/.metadata/LICENSE.txt"))
        )
        api = r.links.get("next", {}).get("url")

    def download(item):
        path = cache / item["path"]

        def valid(file):
            if not file.exists() or file.stat().st_size != item["size"]:
                return False
            if item.get("lfs"):
                return digest(file) == item["lfs"]["oid"]
            h = hashlib.sha1(f"blob {item['size']}\0".encode() + file.read_bytes())
            return h.hexdigest() == item["oid"]

        if valid(path):
            return
        path.parent.mkdir(exist_ok=True, parents=True)
        part = path.with_suffix(path.suffix + ".partial")
        url = f"https://huggingface.co/datasets/{repo}/resolve/{SIMREADY_REVISION}/{item['path']}"
        for attempt in range(4):
            try:
                with requests.get(url, stream=True, timeout=(12, 55)) as response:
                    response.raise_for_status()
                    with part.open("wb") as stream:
                        for block in response.iter_content(1 << 20):
                            stream.write(block)
                if not valid(part):
                    raise ValueError("文件摘要与固定版本不符 " + item["path"])
                os.replace(part, path)
                return
            except (OSError, ValueError, requests.RequestException):
                if attempt == 3:
                    raise
                time.sleep(1 + attempt)

    with ThreadPoolExecutor(max_workers=5) as pool:
        list(pool.map(download, files))


def fetch_handling():

    cache = (ROOT / "outputs/simready_asset_cache" / SIMREADY_REVISION).resolve()
    LIBRARY.mkdir(exist_ok=True, parents=True)
    prepared = {}
    for name in HANDLING:
        package = cache / name / "simready_usd"
        file = LIBRARY / (name + ".usdc")
        if not file.is_file():
            fetch_package(cache, name)
        candidates = [p for p in package.glob("sm_*") if p.suffix in (".usda", ".usdc", ".usd")]
        if len(candidates) != 1:
            raise ValueError(f"{name} 的入口数为 {len(candidates)}")
        source = candidates[0]
        if not file.is_file():
            _visual_layer(source.resolve(), file)
        prepared[name] = {
            **entry(file),
            "source": str(source),
            "source_sha256": digest(source),
            "license": "CC BY 4.0",
            "publisher": "NVIDIA",
            "source_url": f"https://huggingface.co/datasets/nvidia/simready-assets/tree/{SIMREADY_REVISION}/{name}",
        }
    atomic_json(LIBRARY / "handling.json", prepared)
    return prepared


def parts():
    catalog = json.loads((ASSETS / "manifest.json").read_text())["parts"]
    process = json.loads((POWER.parent / "scene.json").read_text())["process_bay"]["assets"]
    for stem in (
        "barrier_fence_metal_a02",
        "ibcTank_steel_stainless_a01",
        "equipment_airCompressor_a01",
        "branch_valve",
        "pump_skid",
    ):
        file = POWER.parent / "process_assets" / (stem + ".usdc")
        record = entry(file)
        source = process.get(stem) or process.get(
            {"pump_skid": "CirculationPump", "branch_valve": "BranchValve"}.get(stem)
        )
        if source:
            record.update(source=source["source"], source_sha256=source["sha256"])
            if source.get("url"):
                record.update(source_url=source["url"], license=source["license"])
            if source.get("prim"):
                record["independent_equipment_prim"] = source["prim"]
        else:
            record.update(source="本机工艺管路 CAD 独立设备分件", source_sha256=record["sha256"])
        catalog[stem] = record
    # 取安装几何子树，移除 ROS 图和物理驱动。场景中的线侧机械臂是静态工装。
    file = LIBRARY / "rm65_cell_arm.usdc"
    source = ARM.resolve(strict=True)
    stamp = file.with_suffix(".json")
    fingerprint = digest(source)
    if (
        not file.exists()
        or not stamp.exists()
        or json.loads(stamp.read_text())["source_sha256"] != fingerprint
    ):
        _visual_layer(source, file, reference_prim="/rm65_right_arm_gripper/Geometry")
        atomic_json(stamp, {"source": str(source), "source_sha256": fingerprint})
    catalog["RM65"] = {**entry(file), "source": str(source), "source_sha256": fingerprint}
    if (LIBRARY / "handling.json").exists():
        catalog.update(json.loads((LIBRARY / "handling.json").read_text()))
    if (LIBRARY / "yard_assets.json").is_file():
        catalog.update(json.loads((LIBRARY / "yard_assets.json").read_text()))
    return catalog


if __name__ == "__main__":
    fetch_handling()
