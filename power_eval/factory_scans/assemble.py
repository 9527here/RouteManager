"""独立可编辑的双柜暂存层与厂房入口。柜体只引用用户指定的两个模型根。"""

import json
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

from power_eval.protocol import digest

from .geometry import add_lights, camera_prim, new_scene
from .sources import D3, POWER


def assemble(key, folder):
    folder = folder.resolve()
    plan = json.loads((folder / "views.json").read_text())
    spec = plan["staging"]
    cab = Usd.Stage.CreateNew(str(folder / "cabinets.usda"))
    UsdGeom.SetStageUpAxis(cab, "Z")
    UsdGeom.SetStageMetersPerUnit(cab, 1.0)
    root = UsdGeom.Xform.Define(cab, "/World")
    cab.SetDefaultPrim(root.GetPrim())
    yaw = spec["yaw_deg"]
    a = math.radians(yaw)
    rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    devices = []
    for (node, title, source, prim), center in zip(
        (("PowerCabinet", "原动力柜", POWER, "/World/PowerCabinet"), ("D3", "GGD-D3", D3, "/D3")),
        spec["centers_m"],
        strict=True,
    ):
        source = source.resolve(strict=True)
        xf = UsdGeom.Xform.Define(cab, "/World/" + node)
        xf.GetPrim().GetReferences().AddReference(str(source), prim)
        xf.ClearXformOpOrder()
        d = (
            UsdGeom.BBoxCache(0, ["default", "render"])
            .ComputeUntransformedBound(xf.GetPrim())
            .ComputeAlignedRange()
        )
        anchor = np.array(center, dtype=float)
        anchor[:2] -= rot @ np.asarray(d.GetMidpoint())[:2]
        anchor[2] -= d.GetMin()[2]
        xf.AddTranslateOp().Set(Gf.Vec3d(*anchor.tolist()))
        xf.AddRotateZOp().Set(yaw)
        xf.GetPrim().SetDisplayName(title + "（暂存）")
        devices.append(
            {
                "id": node,
                "file": str(source),
                "prim": prim,
                "sha256": digest(source),
                "temporary_position_m": anchor.tolist(),
                "yaw_deg": yaw,
            }
        )
    cab.GetRootLayer().Save()
    stage = new_scene(folder / "world.usda", "/World/Views/overview")
    stage.GetRootLayer().subLayerPaths = ["cabinets.usda"]
    env = UsdGeom.Xform.Define(stage, "/World/Factory")
    env.GetPrim().GetReferences().AddReference("environment.usda", "/World/Factory")
    for n in ("overview", "aisle"):
        camera_prim(stage, "/World/Views/" + n, plan["views"][n])
    camera_prim(stage, "/World/Views/cabinets", plan["cabinets"])
    add_lights(stage)
    if plan.get("asset_layout"):
        sky = UsdLux.DomeLight.Get(stage, "/World/Lighting/Sky")
        from .layout_assets import LIBRARY

        sky.CreateTextureFileAttr(str((LIBRARY / "daylight.hdr").resolve(strict=True)))
        sky.CreateTextureFormatAttr("latlong")
        sky.CreateIntensityAttr((1700 if key == "basf_clear" else 1450) if plan["outdoor"] else 320)
        sky.AddRotateZOp().Set(32.0 if key != "basf_clear" else 87.0)
        sun = UsdLux.DistantLight.Get(stage, "/World/Lighting/Sun")
        sun.CreateIntensityAttr((8500 if key == "basf_clear" else 5400) if plan["outdoor"] else 700)
        sun.CreateAngleAttr(1.35 if key == "basf_clear" else 4.0)
    keylight = UsdLux.RectLight.Define(stage, "/World/Lighting/InspectionFill")
    aim = np.asarray(plan["cabinets"]["target"])
    position = np.asarray(plan["cabinets"]["eye"]) + [0, 0, 0.4]
    keylight.MakeMatrixXform().Set(
        Gf.Matrix4d()
        .SetLookAt(Gf.Vec3d(*position.tolist()), Gf.Vec3d(*aim.tolist()), Gf.Vec3d(0, 0, 1))
        .GetInverse()
    )
    keylight.CreateWidthAttr(2.3)
    keylight.CreateHeightAttr(1.2)
    keylight.CreateIntensityAttr(740.0 if plan.get("asset_layout") else 4300.0)
    keylight.CreateSpecularAttr(0.2)
    UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    stage.GetRootLayer().Save()
    return devices
