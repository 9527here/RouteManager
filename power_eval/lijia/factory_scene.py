"""把已发布的礼嘉可编辑厂房及原柜位封装成可独立运行的 H012 评测工位。"""

import argparse
import json
import shutil
import tempfile
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdUtils

from power_eval.protocol import atomic_json, digest


def localize_environment(source, dest):
    layers, files, missing = UsdUtils.ComputeAllDependencies(str(source))
    if missing:
        raise ValueError(f"礼嘉可编辑环境有未解析的依赖 {missing}")
    paths = {Path(l.identifier).resolve() for l in layers} | {Path(f).resolve() for f in files}
    targets = {p: dest / p.name for p in paths}
    if len(set(targets.values())) != len(targets):
        raise ValueError("厂房物料同名，需要分别定位")
    for src in paths:
        layer = Sdf.Layer.FindOrOpen(str(src)) if src.suffix in (".usd", ".usdc", ".usda") else None
        if layer is None:
            shutil.copy2(src, targets[src])
            continue
        new = Sdf.Layer.CreateNew(str(targets[src]))
        new.TransferContent(layer)

        def relative(asset):
            resolved = Path(Sdf.ComputeAssetPathRelativeToLayer(layer, asset)).resolve()
            return "./" + targets[resolved].name

        UsdUtils.ModifyAssetPaths(new, relative)
        new.Save()


def write_package(original, robot_package, dest):
    scene = dest / "scene"
    scene.mkdir(parents=True)
    manifest = json.loads((original / "scene.json").read_text())
    acceptance = json.loads((original / "validation.json").read_text())
    if manifest["id"] != "lijia" or any(digest(original / n) != h for n,h in acceptance["rendered_layers_sha256"].items()):
        raise ValueError("输入场景与礼嘉工厂已验收的三份 USD 层不符")
    localize_environment(original / "environment.usda", scene)
    src = Sdf.Layer.FindOrOpen(str(original / manifest["editable_world"]))
    hdr = Path(dome_texture(original / manifest["editable_world"]))
    shutil.copy2(hdr, scene / hdr.name)
    template = Sdf.Layer.FindOrOpen(str(robot_package / "scene/lijia_h012.usda"))
    for name in ("H012_R4", "PowerCabinet", "GGD-D3"):
        shutil.copytree(robot_package / "assets" / name, dest / "assets" / name)
    entry = scene / "lijia_factory_h012.usda"
    layer = Sdf.Layer.CreateNew(str(entry))
    layer.TransferContent(src)
    layer.subLayerPaths = []
    UsdUtils.ModifyAssetPaths(layer, lambda a: "./" + hdr.name if Path(a).name == hdr.name else a)
    layer.GetPrimAtPath("/World/Factory").name = "Hall"
    for name in ("Carrier", "PowerCabinet", "D3", "PhysicsScene"):
        path = "/World/" + name
        Sdf.CopySpec(template, path, layer, path)
    stage = Usd.Stage.Open(layer)
    # 现有接触评分将 /World/Hall/Slab 视作允许的地坪；从同一层引用原几何、材质和碰撞。
    foundation = "/World/Hall/Ground/Foundation"
    stage.DefinePrim("/World/Hall/Slab").GetReferences().AddReference("./environment.usda", "/World/Factory/Ground/Foundation")
    stage.OverridePrim(foundation).SetActive(False)
    original_stage = Usd.Stage.Open(str(original / manifest["editable_world"]))
    cache = UsdGeom.XformCache()
    source_manifest = json.loads((robot_package / "scene/scene.json").read_text())
    layout = json.loads((robot_package / "scene/layout.json").read_text())
    version = "lijia-editable-factory-h012-r4-btn05-" + digest(original / "environment.usda")[:8]
    layout["scene_version"] = version
    positions = {}
    for obj in layout["devices"]:
        key = obj["id"]
        path = "/World/" + ("PowerCabinet" if key == "cab_01" else "D3")
        mat = cache.GetLocalToWorldTransform(original_stage.GetPrimAtPath(path))
        pos, qt = mat.ExtractTranslation(), mat.ExtractRotationQuat()
        obj["pose"] = {"position": list(pos), "orientation": [*qt.GetImaginary(), qt.GetReal()]}
        prim = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        prim.MakeMatrixXform().Set(mat)
        positions[key] = pos
    cab = positions["cab_01"]
    dock = [cab[0] + 1.125, cab[1] - 0.025, 180]
    stage.GetPrimAtPath("/World/Carrier").GetAttribute("xformOp:translate").Set(Gf.Vec3d(*dock[:2], 0))
    layer.Save()
    width, depth, height = manifest["dimensions_m"]
    atomic_json(scene / "layout.json",layout)
    devices=json.loads((robot_package/"scene/devices.json").read_text())
    for item in devices["devices"]:
        item["pose"]=next(d["pose"] for d in layout["devices"] if d["id"]==item["id"])
    devices["scene_version"]=version
    atomic_json(scene/"devices.json",devices)
    atomic_json(scene / "scene.json", {
        "scene": entry.name, "scene_sha256": digest(entry), "scene_version": version,
        "robot": source_manifest["robot"], "robot_sha256": source_manifest["robot_sha256"],
        "source_layout": "factory_layouts/lijia", "source_layers": acceptance["rendered_layers_sha256"],
        "dimensions_m": [width, depth, height],
        "factory_navigation": {"bounds_xy_m": [-width/2, -depth/2, width/2, depth/2],
                               "starts_xy_yaw_deg": [dock, [-16.38, 8.02, 180], [-16, -2, 180], [16, -2, 180]]},
    })
    layers, assets, missing = UsdUtils.ComputeAllDependencies(str(entry))
    paths = [Path(l.identifier).resolve() for l in layers] + [Path(a).resolve() for a in assets]
    if missing or any(not p.is_relative_to(dest) or p.suffix == ".nurec" for p in paths):
        raise ValueError("可编辑版包含包外、缺失或扫描运行依赖")


def dome_texture(world):
    stage = Usd.Stage.Open(str(world))
    return stage.GetPrimAtPath("/World/Lighting/Sky").GetAttribute("inputs:texture:file").Get().resolvedPath


def build(original, robot_package, dest):
    if dest.exists():
        raise FileExistsError(f"请选择新的交付目录 {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        staged = Path(tmp) / "package"
        write_package(original, robot_package, staged)
        staged.rename(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("original", "robot_package", "dest"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    build(args.original.resolve(), args.robot_package.resolve(), args.dest.resolve())
