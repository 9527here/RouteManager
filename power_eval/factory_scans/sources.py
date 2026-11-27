"""真实厂房扫描来源。相同 NuRec 和网格的重打包只对应一个场景。"""

import hashlib
import json
import os
import zipfile
import zlib

from power_eval.protocol import ROOT, atomic_json

LIB = ROOT / "third_party/vla_assets/L2_仿真运行/场景"
DIGITAL = ROOT.parent / "digital_asset"
OUTPUT = ROOT / "outputs/factory_scan_restorations"
D3 = ROOT.parent / "data/第20版_20261120_D3清晰铭牌资产/GGD_D3_IsaacSim62/GGD_D3.usda"
POWER = ROOT / "outputs/factory_nav_power_switchgear_release/power_cabinet.usda"

# 文件名中「泉州1」与福州电力院是同一批采集。巴斯夫的 BSF.usdz 与第二次导出相同。
FIELDS = (
    (
        "feihua_1f",
        "飞华一楼",
        LIB / "FH12_2026-08-27-120235一楼_usdz/usdz/lcc-usdz-result/mesh-model.usdz",
    ),
    (
        "feihua_2f",
        "飞华二楼",
        LIB / "FHL1048_2026-08-27-104911二楼_usdz/usdz/lcc-usdz-result/mesh-model.usdz",
    ),
    ("kemira", "凯米拉", LIB / "凯米拉/lcc-usdz-result/mesh-model.usdz"),
    (
        "jialihe_b",
        "嘉利合 B 区",
        LIB / "重庆市嘉利合新材料科技有限公司(B区)usdz/lcc-usdz-result/mesh-model.usdz",
    ),
    ("basf", "上海巴斯夫", LIB / "上海巴斯夫/原始usdz/lcc_usdz/BSF.usdz"),
    (
        "basf_clear",
        "上海巴斯夫 · 晴天采集",
        LIB / "上海巴斯夫_天气好/usdz/lcc-usdz-result/mesh-model.usdz",
    ),
    (
        "lijia",
        "礼嘉",
        LIB
        / "礼嘉/home/xwl/Collected_lijia_0709/home/jl/LJGC1_2026-06-03-175645/usdz/lcc-usdz-result/model.usdz",
    ),
    ("fuzhou", "福州电力院（泉州1）", LIB / "泉州1/lcc-usdz-result/mesh-model.usdz"),
    ("quanzhou", "泉州", LIB / "泉州/lcc-usdz-result/mesh-model.usdz"),
    ("quanzhou_empty", "泉州 · 无人版", DIGITAL / "泉州无人版/lcc-usdz-result/mesh-model.usdz"),
    ("quanzhou_3", "泉州小区（泉州3）", LIB / "泉州3/lcc-usdz-result/mesh-model.usdz"),
)
SITES = {key: (name, archive) for key, name, archive in FIELDS}
LIJIA_MESH = (
    LIB
    / "礼嘉/home/xwl/Collected_lijia_0709/home/jl/LJGC1_2026-06-03-175645/usdz/mesh-files/lijia0612.usdc"
)
OLD = ROOT.parent / "data/_archive_simManager/environment"
LOOSE = {
    "feihua_1f": OLD / "fh12_1f",
    "feihua_2f": OLD / "fhl1048_2f",
    "kemira": OLD / "kemila",
    "jialihe_b": OLD / "jialihe",
    "basf": LIB / "上海巴斯夫/原始usdz/lcc_usdz/extracted",
    "basf_clear": LIB / "上海巴斯夫_天气好/usdz/lcc-usdz-result/model",
    "fuzhou": LIB / "泉州1/lcc-usdz-result/model",
    "quanzhou_3": ROOT.parent / "VLA/simManager/outputs/gauss_humanoid_cabinets/qz3_source",
}


def _copy_verified_member(bundle, name, local, dest, item, link_source):
    sha = hashlib.sha256()
    crc = 0
    tmp = dest.with_suffix(dest.suffix + ".partial")
    if tmp.exists() or tmp.is_symlink():
        tmp.unlink()
    with local.open("rb") if link_source else bundle.open(name) as stream:
        write = None if link_source else tmp.open("wb")
        try:
            while data := stream.read(4 << 20):
                sha.update(data)
                crc = zlib.crc32(data, crc)
                if write:
                    write.write(data)
        finally:
            if write:
                write.close()
    if crc != item.CRC:
        if tmp.is_file():
            tmp.unlink()
        return None
    if link_source:
        tmp.symlink_to(local.resolve())
    os.replace(tmp, dest)
    return sha.hexdigest()


def inventory(site):
    label, archive = SITES[site]
    archive = archive.resolve(strict=True)
    out = (OUTPUT / site / "source").resolve()
    out.mkdir(parents=True, exist_ok=True)
    old = json.loads((out / "members.json").read_text()) if (out / "members.json").is_file() else {}
    members = {}
    with zipfile.ZipFile(archive) as bundle:
        for name in ("gauss.usda", "model.nurec", "mesh.usd"):
            if name not in bundle.namelist():
                if site == "lijia" and name == "mesh.usd":
                    continue
                raise ValueError(f"{site} 缺少 {name}")
            item = bundle.getinfo(name)
            dest = out / name
            prev = old.get("members", {}).get(name, {})
            if (
                dest.is_file()
                and dest.stat().st_size == item.file_size
                and prev.get("crc32") == f"{item.CRC:08x}"
                and dest.stat().st_mtime_ns == prev.get("mtime_ns")
            ):
                members[name] = prev
                continue
            local = LOOSE.get(site, out / "unused") / name
            use_local = local.is_file() and local.stat().st_size == item.file_size

            digest = _copy_verified_member(bundle, name, local, dest, item, use_local)
            if digest is None and use_local:
                digest = _copy_verified_member(bundle, name, local, dest, item, False)
            if digest is None:
                raise ValueError(f"{site} / {name} 校验失败")
            members[name] = {
                "sha256": digest,
                "crc32": f"{item.CRC:08x}",
                "bytes": item.file_size,
                "mtime_ns": dest.stat().st_mtime_ns,
            }
    if site == "lijia":
        mesh = LIJIA_MESH.resolve(strict=True)
        members["companion_mesh"] = {
            "path": str(mesh),
            "prim": "/root/lijia/lijia",
            "sha256": hashlib.sha256(mesh.read_bytes()).hexdigest(),
        }
    info = {"id": site, "label": label, "archive": str(archive), "members": members}
    atomic_json(out / "members.json", info)
    return info


if __name__ == "__main__":
    import sys

    for key in sys.argv[1:] or SITES:
        info = inventory(key)
        print(key, info["members"]["model.nurec"]["sha256"], flush=True)
