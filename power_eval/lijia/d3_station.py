"""为礼嘉可编辑工厂发布一份独立的 D3 操作工位，保留输入厂房和柜体原件。"""

import argparse
import json
import shlex
import shutil
import tempfile
import zipfile
from pathlib import Path

from pxr import Usd, UsdPhysics, UsdUtils

from power_eval.lijia.scene import device_inventory
from power_eval.protocol import ROOT, atomic_json, digest
from power_eval.unified.contract import D3_TYPE


def build(factory, cabinet, catalog, receipt, destination, agent_url=None):
    cabinet = cabinet.resolve(strict=True)
    source = cabinet / "GGD_D3.usda"
    accepted = json.loads(receipt.read_text())
    sha = digest(source)
    if accepted["cabinet_sha256"] != sha or digest(catalog.with_name(source.name)) != sha:
        raise ValueError("操作清单、资产验收记录和指定的 D3 USD 版本不一致")
    operators = json.loads(catalog.read_text())["physics"]["operators"]
    cabinet_stage = Usd.Stage.Open(str(source))
    root = cabinet_stage.GetDefaultPrim()
    for op in operators:
        joint = UsdPhysics.Joint(cabinet_stage.GetPrimAtPath(root.GetPath().AppendPath(op["joint"])))
        body = [root.GetPath().AppendPath(op["body"])]
        if joint and joint.GetBody1Rel().GetTargets() == body:
            continue
        # 新版急停沿导向件压入，帽体通过单独的右旋关节装在导向件上。
        if joint and (reset := op.get("twist_reset")):
            extra = cabinet_stage.GetPrimAtPath(root.GetPath().AppendPath(reset["joint"]))
            twist = UsdPhysics.RevoluteJoint(extra)
            guide = joint.GetBody1Rel().GetTargets()
            if twist and len(guide) == 1 and twist.GetBody0Rel().GetTargets() == guide and twist.GetBody1Rel().GetTargets() == body:
                continue
        raise ValueError(f"操作清单中的 {op['key']} 与 USD 关节或活动刚体不匹配")
    if len({op["joint"] for op in operators}) != accepted["dofs"]:
        raise ValueError("可操作关节数与交付验收记录不一致")
    layers, assets, missing = UsdUtils.ComputeAllDependencies(str(source))
    resolved = [Path(layer.realPath) for layer in layers] + [Path(f) for f in assets]
    if missing or not all(p.resolve().is_relative_to(cabinet) for p in resolved):
        raise ValueError(f"D3 包有缺失或包外依赖 {missing}")
    if destination.exists():
        raise FileExistsError(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        release = Path(tmp) / "release"
        scene = release / "scene"
        shutil.copytree(factory / "scene", scene)
        for asset in ("H012_R4", "PowerCabinet"):
            shutil.copytree(factory / "assets" / asset, release / "assets" / asset)
        shutil.copytree(cabinet, release / "assets/GGD-D3")
        meta = json.loads((scene / "scene.json").read_text())
        layout = json.loads((scene / "layout.json").read_text())
        target, = [d for d in layout["devices"] if d["type"] == D3_TYPE]
        entry = scene / meta["scene"]
        if digest(entry) != meta["scene_sha256"]:
            raise ValueError("礼嘉工厂入口与发布记录不一致")
        stage = Usd.Stage.Open(str(entry))
        prim = stage.GetPrimAtPath("/World/D3")
        if source.name not in {Path(s.layer.realPath).name for s in prim.GetPrimStack()}:
            raise ValueError("工厂未引用指定 D3")
        prim.SetDisplayName("GGD-D3 操作柜")
        stage.GetRootLayer().Save()
        version = "lijia-editable-factory-h012-d3-" + sha[:12]
        layout["scene_version"] = version
        atomic_json(scene / "layout.json", layout)
        atomic_json(scene / "devices.json", device_inventory(stage, layout))
        # 柜前预留运输姿态净空，开机即可从头部观察，由客户端选择如何接近。
        x, y, _ = target["pose"]["position"]
        meta["factory_navigation"]["starts_xy_yaw_deg"] = [[x + 1.30, y, 180.0]]
        meta["scene_version"] = version
        meta["scene_sha256"] = digest(entry)
        inventory = {
            "id": target["id"], "asset_version": cabinet.name, "sha256": sha,
            "joint_topic": "/robot/sim/" + target["id"] + "/joint_states",
            "operators": operators,
        }
        atomic_json(scene / "d3_operators.json", inventory)
        meta["interaction_device"] = {
            "id": target["id"], "asset_version": cabinet.name, "sha256": sha,
            "catalog": "d3_operators.json", "catalog_sha256": digest(scene / "d3_operators.json"),
        }
        atomic_json(scene / "scene.json", meta)
        client_package(scene, agent_url)
        release.rename(destination)


def client_package(scene, agent_url=None):
    doc = ROOT / "docs/礼嘉D3按需收图.md"
    shutil.copyfile(doc, scene / "AGENT.md")
    with zipfile.ZipFile(scene / "agent.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        archive.write(doc, "d3-agent/AGENT.md")
        for name in ("agent_cameras.py", "agent_shm.xml", "run_agent_cameras.sh"):
            archive.write(ROOT / "power_eval/unified" / name, "d3-agent/" + name)
        endpoint = 'export LIJIA_SCENE=d3-demand\n'
        if agent_url:
            endpoint = 'if [[ -z "${LIJIA_SIM_URL:-}" ]]; then export LIJIA_SIM_URL=' + shlex.quote(agent_url) + '; fi\n'
        archive.writestr("d3-agent/run.sh", '#!/usr/bin/env bash\n'+endpoint+
                         'if [[ "${1:-}" != -- ]]; then set -- --count 1 --roles head right_wrist left_wrist "$@"; fi\n'
                         'exec bash "$(dirname "$0")/run_agent_cameras.sh" "$@"\n')


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for argument in ("factory", "cabinet", "catalog", "receipt", "destination"):
        p.add_argument(argument, type=Path)
    p.add_argument("--agent-url", help="Agent 客户端使用的工位 HTTP 地址")
    args = p.parse_args()
    build(**vars(args))
