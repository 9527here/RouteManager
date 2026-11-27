"""从部署布置生成本实例的 USD 层及 Nav2 地图，原始场景只读。"""

import json
from pathlib import Path

import numpy as np

from power_eval.protocol import atomic_json, digest


def build(layout, directory, source):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from power_eval.factory.grid import write_map
    from power_eval.factory.scene import (
        CABINET_PRIM,
        FLOOR,
        GOALS,
        MAP_BOUNDS,
        ROBOT_PRIM,
    )

    from .contract import CABINET_TYPE, D3_TYPE

    release = {}
    source = Path(source).resolve(strict=True)
    manifest = source.with_name("scene.json")
    if manifest.is_file():
        release = json.loads(manifest.read_text())
        version = release.get("version_directory")
        if version and source.name == release.get("scene"):
            if Path(version).name != version or version in (".", ".."):
                raise ValueError("无效的工厂版本目录")
            if digest(source) != release["scene_sha256"]:
                raise ValueError("当前工厂文件与场景清单不符")
            pinned = source.parent.parent / version / source.name
            # 本机归档让旧实例继续引用当轮的建筑。单独复制的交付可直接使用已校验的入口。
            if pinned.is_file():
                if digest(pinned) != release["scene_sha256"]:
                    raise ValueError("归档工厂与当前交付的场景版本不匹配")
                source = pinned.resolve()
    stage = Usd.Stage.CreateNew(str(directory / "scene.usda"))
    stage.GetRootLayer().subLayerPaths = [str(source)]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(216000)
    stage.SetTimeCodesPerSecond(60)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.OverridePrim(CABINET_PRIM).SetActive(False)
    kinds = {CABINET_TYPE: CABINET_PRIM, D3_TYPE: "/World/D3"}
    if any(d["type"] == D3_TYPE for d in layout["devices"]):
        if not stage.GetPrimAtPath(kinds[D3_TYPE]):
            raise ValueError("当前场景缺少 GGD-D3 资产")
        stage.OverridePrim(kinds[D3_TYPE]).SetActive(False)
    scan = release.get("survey_navigation")
    options = {}
    map_bounds = MAP_BOUNDS
    starts = [p for _, p in GOALS.values()]
    if scan:
        if digest(source) != release["scene_sha256"]:
            raise ValueError("礼嘉实景入口与版本清单不一致")
        robot_source = (source.parent / release["robot"]).resolve(strict=True)
        if digest(robot_source) != release["robot_sha256"]:
            raise ValueError("H012 固定快照与实景版本不一致")
        base_image = (source.parent / scan["base_map"]).resolve(strict=True)
        if digest(base_image) != scan["base_map_sha256"]:
            raise ValueError("扫描底图与版本清单不符")
        map_bounds = scan["bounds_xy_m"]
        starts = scan["starts_xy_yaw_deg"]
        options = {"survey_image": base_image, "baked_roots": scan["baked_roots"]}
    paths, descriptions = {}, {}
    stage.DefinePrim("/World/Devices", "Xform")
    for i, device in enumerate(layout["devices"]):
        path = f"/World/Devices/Cabinet_{i}"
        key = device["id"]
        paths[key] = path
        transform = UsdGeom.Xform.Define(stage, path)
        transform.GetPrim().GetReferences().AddReference(
            str(source), kinds[device["type"]]
        )
        position, orientation = (
            device["pose"]["position"],
            device["pose"]["orientation"],
        )
        transform.ClearXformOpOrder()
        transform.AddTranslateOp().Set(Gf.Vec3d(*position))
        transform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Quatd(orientation[3], *orientation[:3])
        )
        # 评测服务在物理子步内统一读行程并驱动外观。
        if device["type"] == CABINET_TYPE:
            stage.OverridePrim(path + "/EvaluationSignal/OnPhysicalPress").SetActive(
                False
            )
        bounds = UsdGeom.BBoxCache(
            Usd.TimeCode.Default(), ["default", "proxy", "render"], False, True
        )
        box = bounds.ComputeUntransformedBound(
            transform.GetPrim()
        ).ComputeAlignedRange()
        descriptions[key] = {
            "pose": device["pose"],
            "type": device["type"],
            "prim": path,
            "local_bounds_m": [list(box.GetMin()), list(box.GetMax())],
            "dimensions_m": list(np.asarray(box.GetMax()) - box.GetMin()),
            "front_axis": [1, 0, 0],
        }
    stage.GetRootLayer().Save()
    atomic_json(
        directory / "scene.json",
        {
            **layout,
            "source": str(source),
            "source_sha256": digest(source),
            "cabinet_geometry": descriptions,
            "starts_xy_yaw_deg": starts,
            **({"survey_navigation": scan} if scan else {}),
        },
    )
    grid = write_map(
        stage, directory, map_bounds, ROBOT_PRIM, FLOOR, (0.015, 2.2), **options
    )
    robot = stage.GetPrimAtPath(ROBOT_PRIM)
    base = stage.GetPrimAtPath(ROBOT_PRIM + "/Geometry/base_link")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), ["default", "proxy", "render", "guide"], False, True
    )
    half = np.zeros(2)
    for p in Usd.PrimRange(robot, Usd.TraverseInstanceProxies()):
        collider = UsdPhysics.CollisionAPI(p)
        if collider and collider.GetCollisionEnabledAttr().Get() is not False:
            box = cache.ComputeRelativeBound(p, base).ComputeAlignedRange()
            if not box.IsEmpty():
                half = np.maximum(
                    half,
                    np.maximum(
                        np.abs(np.asarray(box.GetMin())[:2]),
                        np.abs(np.asarray(box.GetMax())[:2]),
                    ),
                )
    blocked = grid.blocked(half + 0.02)
    for start in starts:
        if not blocked[grid.cell(start[:2])]:
            return paths, grid, start
    raise ValueError("布置已占据全部初始运输工位")
