"""原始 NuRec、真实 H012 与两款柜体在一个米制 map 内组合。"""

import json
import os
import uuid
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

from power_eval.factory.grid import render_map, write_map
from power_eval.factory.scene import CABINET_PRIM, ROBOT_PRIM
from power_eval.factory_scans.geometry import camera_prim
from power_eval.factory_scans.sources import D3, OUTPUT, POWER
from power_eval.protocol import atomic_json, digest
from power_eval.unified.contract import CABINET_TYPE, D3_TYPE

from . import DIRECTORY
from .robot import pin
from .survey import BOUNDS, FLOOR, OBSTACLES, SOURCE_HASH
from .survey import build as survey_build

GOALS = {
    "cabinet": {"name": "Btn05 近操作位", "xy_yaw_deg": [1.125, -0.025, 180.0]},
    "approach": {"name": "柜前接近位", "xy_yaw_deg": [3.65, -0.025, 180.0]},
    "ramp": {"name": "坡道旁通行点", "xy_yaw_deg": [7.125, -0.025, 180.0]},
    "start": {"name": "一层通道起点", "xy_yaw_deg": [11.125, -0.025, 180.0]},
}
VERSION = "lijia-full-nurec-h012-r4-btn05-v1"
VIEWS = {
    "Overview": ((3.85, 4.15, 2.15), (0.45, -0.75, 1.08)),
    "Aisle": ((6.15, -5.8, 2.34), (1.1, 0.1, 1.10)),
    "Cabinet": ((3.65, 1.75, 1.70), (0.12, 0.53, 1.12)),
    "Control": ((0.70, 0.43, 1.30), (0.222, 0.125, 1.147)),
    "SwitchgearAisle": ((3.3, 2.12, 1.73), (0.22, 0.44, 1.0)),
}


def device_inventory(stage, layout):
    cache = UsdGeom.XformCache()
    devices = []
    for device in layout["devices"]:
        power = device["type"] == CABINET_TYPE
        path = CABINET_PRIM if power else "/World/D3"
        root = stage.GetPrimAtPath(path)
        base = cache.GetLocalToWorldTransform(root)
        box = (
            UsdGeom.BBoxCache(0, ["default", "render"])
            .ComputeUntransformedBound(root)
            .ComputeAlignedRange()
        )
        components = []
        for prim in Usd.PrimRange(root):
            if not prim.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(prim)
            moving = joint.GetBody1Rel().GetTargets()
            item = {
                "path": prim.GetPath().MakeRelativePath(root.GetPath()).pathString,
                "schema": prim.GetTypeName(),
            }
            if moving:
                body = stage.GetPrimAtPath(moving[0])
                if body:
                    local = cache.GetLocalToWorldTransform(body) * base.GetInverse()
                    quat = local.ExtractRotationQuat()
                    item["body1"] = moving[0].MakeRelativePath(root.GetPath()).pathString
                    item["rest_pose_local"] = {
                        "position": list(local.ExtractTranslation()),
                        "orientation": [*quat.GetImaginary(), quat.GetReal()],
                    }
            if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint):
                item["axis"] = prim.GetAttribute("physics:axis").Get()
                item["limits_usd"] = [
                    prim.GetAttribute(n).Get() for n in ("physics:lowerLimit", "physics:upperLimit")
                ]
                item["units"] = "degrees" if prim.IsA(UsdPhysics.RevoluteJoint) else "m"
                item["limits_usd"] = [
                    v if v is not None and np.isfinite(v) else None for v in item["limits_usd"]
                ]
            components.append(item)
        devices.append(
            {
                **device,
                "prim": path,
                "front_axis": [1, 0, 0],
                "local_bounds_m": [list(box.GetMin()), list(box.GetMax())],
                "joints": components,
                "scored_components": {
                    device["id"] + "/btn_05": {
                        "states": {"lit": "bool", "pressed": "bool"},
                        "events": ["press", "release"],
                    }
                }
                if power
                else {},
            }
        )
    return {"frame_id": "map", "scene_version": layout["scene_version"], "devices": devices}


def make(out=DIRECTORY):
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    survey = (
        survey_build(out)
        if not (out / "survey.json").exists()
        else json.loads((out / "survey.json").read_text())
    )
    raw = Path(survey["gaussian_file"])
    if digest(raw) != SOURCE_HASH:
        raise ValueError("礼嘉原始高斯文件摘要不符")
    source = Path(survey["entry_usd"])
    m = np.array(survey["scan_to_map_row_matrix"])
    published = out / "lijia_h012.usda"
    draft = out / (".lijia_build_" + uuid.uuid4().hex + ".usda")
    stage = Usd.Stage.CreateNew(str(draft))
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetTimeCodesPerSecond(60)
    stage.SetEndTimeCode(216000)
    stage.GetRootLayer().subLayerPaths = ["survey_collision.usdc"]
    scan = UsdGeom.Xform.Define(stage, "/World/LijiaScan")
    scan.GetPrim().GetReferences().AddReference(str(source), "/World")
    scan.MakeMatrixXform().Set(Gf.Matrix4d(m.tolist()))
    scan.GetPrim().SetDisplayName("礼嘉原始 3DGS")
    robot, robot_version = pin(out)
    release_version = VERSION + "-" + robot_version["files"]["humanoid_robot.usd"][:8]
    carrier = UsdGeom.Xform.Define(stage, "/World/Carrier")
    x, y, yaw = GOALS["cabinet"]["xy_yaw_deg"]
    carrier.AddTranslateOp().Set((x, y, 0))
    carrier.AddRotateZOp().Set(yaw)
    art = UsdGeom.Xform.Define(stage, ROBOT_PRIM)
    art.GetPrim().GetReferences().AddReference(str(robot), "/World/H012Mobile")
    stage.OverridePrim(ROBOT_PRIM + "/ROS2").SetActive(False)
    cabinet = UsdGeom.Xform.Define(stage, CABINET_PRIM)
    cabinet.GetPrim().GetReferences().AddReference(str(POWER.resolve(strict=True)), CABINET_PRIM)
    cabinet.ClearXformOpOrder()
    spare = UsdGeom.Xform.Define(stage, "/World/D3")
    spare.GetPrim().GetReferences().AddReference(str(D3.resolve(strict=True)), "/D3")
    spare.ClearXformOpOrder()
    spare.AddTranslateOp().Set((0.05, 1.55, 0.0))
    spare.GetPrim().SetDisplayName("GGD-D3（暂存）")
    physics = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics.CreateGravityDirectionAttr((0, 0, -1))
    physics.CreateGravityMagnitudeAttr(9.81)
    physics.GetPrim().AddAppliedSchema("PhysxSceneAPI")
    physics.GetPrim().CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(
        240
    )
    lights = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    lights.CreateIntensityAttr(640)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Daylight")
    sun.CreateIntensityAttr(1500)
    sun.CreateAngleAttr(12)
    sun.AddRotateXYZOp().Set((32, -22, -24))
    fill = UsdLux.RectLight.Define(stage, "/World/Lighting/PanelFill")
    fill.MakeMatrixXform().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(3.5, 1.6, 3.3), Gf.Vec3d(0, 0.6, 1), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    fill.CreateWidthAttr(3.6)
    fill.CreateHeightAttr(2.1)
    fill.CreateIntensityAttr(1700)
    fill.CreateSpecularAttr(0.25)
    for name, (eye, target) in VIEWS.items():
        cam = camera_prim(stage, "/World/Cameras/" + name, {"eye": eye, "target": target})
        if name == "Control":
            cam.CreateFocalLengthAttr(29)
    ref = json.loads((OUTPUT / "lijia/views.json").read_text())["views"]["overview"]

    def placed(p):
        return (np.array(p) @ m[:3, :3] + m[3, :3]).tolist()

    camera_prim(stage, "/World/Cameras/Gallery", {k: placed(ref[k]) for k in ("eye", "target")})
    raw_settings = Usd.Stage.Open(str(source)).GetRootLayer().customLayerData.get("renderSettings", {})
    stage.GetRootLayer().customLayerData = {
        "cameraSettings": {"boundCamera": "/World/Cameras/Overview"},
        "renderSettings": raw_settings,
    }
    stage.GetRootLayer().Save()
    if published.is_file() and digest(published) == digest(draft):
        draft.unlink()
    else:
        if published.is_file():
            from power_eval.gui_demo import alive, read

            if any(alive(read(f)) for f in (out / "active.json", out / "gui/session.json")):
                draft.unlink()
                raise RuntimeError(
                    "发布内容已变化，当前物理实例正在引用旧层。请先停止礼嘉实例，或为新版本选择独立的输出目录。"
                )
        os.replace(draft, published)
    static = {
        "bounds_xy_m": list(BOUNDS),
        "starts_xy_yaw_deg": [p["xy_yaw_deg"] for p in GOALS.values()],
        "base_map": "survey_ground.pgm",
        "base_map_sha256": survey["base_map_sha256"],
        "baked_roots": [OBSTACLES],
        "metric_surfaces": "metric_surfaces.npz",
        "metric_surface_sha256": survey["metric_surface_sha256"],
        "full_nurec_sha256": SOURCE_HASH,
    }
    poses = lambda p: {"position": p, "orientation": [0.0, 0.0, 0.0, 1.0]}
    layout = {
        "scene_version": release_version,
        "frame_id": "map",
        "devices": [
            {"id": "cab_01", "type": CABINET_TYPE, "pose": poses([0.0, 0.0, 0.0])},
            {"id": "d3_01", "type": D3_TYPE, "pose": poses([0.05, 1.55, 0.0])},
        ],
    }
    atomic_json(out / "layout.json", layout)
    atomic_json(out / "devices.json", device_inventory(stage, layout))
    record = {
        "scene": "lijia_h012.usda",
        "scene_sha256": digest(out / "lijia_h012.usda"),
        "scene_version": release_version,
        "frame_id": "map",
        "robot": str(robot),
        "robot_sha256": digest(robot),
        "robot_release_zip_sha256": robot_version["archive_sha256"],
        "scored": "cab_01/btn_05",
        "placed_device_types": {"cab_01": CABINET_TYPE, "d3_01": D3_TYPE},
        "survey_navigation": static,
        "cabinet": {"source": str(POWER.resolve()), "prim": CABINET_PRIM, "sha256": digest(POWER)},
        "d3": {"source": str(D3.resolve()), "sha256": digest(D3)},
        "ground": "map 的 z=0 为礼嘉一层实扫地面的拟合平面。原动力柜正面为 map +X。",
        "goals": GOALS,
        "scan": survey,
    }
    atomic_json(out / "scene.json", record)
    grid = write_map(
        stage,
        out,
        BOUNDS,
        ROBOT_PRIM,
        FLOOR,
        (0.015, 2.2),
        survey_image=out / static["base_map"],
        baked_roots=static["baked_roots"],
    )
    b = grid.blocked((0.737, 0.48))
    route = grid.plan(GOALS["start"]["xy_yaw_deg"][:2], GOALS["cabinet"]["xy_yaw_deg"][:2], b)
    if any(b[grid.cell(v["xy_yaw_deg"][:2])] for v in GOALS.values()):
        raise ValueError("实扫地图的候选站位净空不足")
    marks = {**GOALS, "d3": {"name": "GGD-D3 根原点", "xy_yaw_deg": [0.05, 1.55, 0.0]}}
    render_map(grid, out / "map_overview.png", marks, route, survey=True)
    from scipy.spatial.transform import Rotation

    inverse = np.linalg.inv(m)
    d3_local = np.array([0.05, 1.55, 0])
    scan_position = (d3_local @ inverse[:3, :3] + inverse[3, :3]).tolist()
    scan_quat = Rotation.from_matrix(inverse[:3, :3].T).as_quat()
    footprint = (
        UsdGeom.BBoxCache(0, ["default", "render"])
        .ComputeWorldBound(spare.GetPrim())
        .ComputeAlignedRange()
    )
    atomic_json(
        out / "d3_pose.json",
        {
            "id": "d3_01",
            "model": str(D3.resolve()),
            "reference_point": "D3 USD 根原点，柜门正面 +X",
            "standalone_prim": "/World/D3",
            "map": poses(d3_local.tolist()),
            "original_scan": {"position": scan_position, "orientation": scan_quat.tolist()},
            "world_bounds_m": [list(footprint.GetMin()), list(footprint.GetMax())],
            "units": "m, quaternion xyzw",
            "map_from_scan_row_matrix": m.tolist(),
        },
    )
    atomic_json(
        out / "route.json",
        {
            "map_id": release_version,
            "waypoints_m": route,
            "method": "按收臂运输包络和余量在最终栅格规划",
        },
    )
    return out / "lijia_h012.usda"


if __name__ == "__main__":
    print(make())
