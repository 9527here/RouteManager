"""动力柜仿真自保持回路。原厂 USD 只读，单独的外观和原生 Action Graph 写在场景叠加层。"""

from pathlib import Path

from power_eval.protocol import atomic_json, digest

BUTTON = "Btn05"
DEFAULT_OUTPUTS = ("Btn05",)
SIGNAL = "/World/PowerCabinet/EvaluationSignal"
GRAPH = SIGNAL + "/OnPhysicalPress"
SURFACE = SIGNAL + "/Lens/Surface"
PRESSED_MM = 4.5
RELEASED_MM = 0.5
ON_COLOR = (0.12, 7.0, 0.20)
ON_INTENSITY = 65.0


def emitter(number):
    return f"/World/PowerCabinet/{number}_Base/{number}/EvaluationLight"


def author_layer(folder, targets=DEFAULT_OUTPUTS):
    import json

    import omni.graph.core as og
    import omni.usd
    import usdrt
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

    folder = Path(folder).resolve()
    name = "power_cabinet.usda"
    file = folder / name
    stage = Usd.Stage.CreateNew(str(file))
    stage.GetRootLayer().subLayerPaths = ["factory.usda"]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(216000.0)
    stage.SetTimeCodesPerSecond(60.0)
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Cameras/Overview"},
                                           "signGeometryRevision": "two_readable_faces_v2",
                                           "geometrySha256": digest(folder/"factory.usda")}
    # 默认评测入口的原生灯图无需脚本节点。ROS 驱动仍可通过同一场景的变体选用。
    carrier = stage.GetPrimAtPath("/World/Carrier")
    modes = carrier.GetVariantSets().AddVariantSet("controlMode")
    for mode, active in (("ROS2", True), ("Evaluation", False)):
        modes.AddVariant(mode)
        modes.SetVariantSelection(mode)
        with modes.GetVariantEditContext():
            stage.GetPrimAtPath("/World/Carrier/H012Mobile/ROS2").SetActive(active)
    modes.SetVariantSelection("Evaluation")
    info = stage.DefinePrim(SIGNAL, "Scope")
    info.CreateAttribute("factory:button", Sdf.ValueTypeNames.String).Set(BUTTON)
    info.CreateAttribute("factory:lampOutputs", Sdf.ValueTypeNames.StringArray).Set(list(targets))
    info.CreateAttribute("factory:lampOn", Sdf.ValueTypeNames.Bool).Set(False)
    material = UsdShade.Material.Define(stage, SIGNAL + "/Lens")
    shader = UsdShade.Shader.Define(stage, SURFACE)
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((0.013, 0.301, 0.054))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.50)
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set((0.0, 0.0, 0.0))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    for number in targets:
        path = f"/World/PowerCabinet/{number}_Base/{number}"
        mesh = UsdGeom.Mesh.Get(stage, path + "/" + number)
        if not mesh:
            raise ValueError("找不到灯面 " + number)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
        lamp = UsdLux.SphereLight.Define(stage, emitter(number))
        # 各帽面的局部原点不同，前沿按本柜的真实网格位置求取。
        cache = UsdGeom.XformCache()
        mat = (
            cache.GetLocalToWorldTransform(mesh.GetPrim())
            * cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).GetInverse()
        )
        face = max(mat.Transform(Gf.Vec3d(*v))[0] for v in mesh.GetPointsAttr().Get())
        lamp.AddTranslateOp().Set((face + 0.002, 0.0, 0.0))
        lamp.CreateRadiusAttr(0.007)
        lamp.CreateColorAttr((0.1, 1.0, 0.13))
        lamp.CreateIntensityAttr(0.0)
        lamp.CreateSpecularAttr(0.08)
    button_path = f"/World/PowerCabinet/{BUTTON}_Base/{BUTTON}"
    x0 = (
        UsdGeom.Xformable(stage.GetPrimAtPath(button_path))
        .GetLocalTransformation()
        .ExtractTranslation()[0]
    )
    stage.GetRootLayer().Save()
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(file)):
        raise RuntimeError("无法挂载灯光层")
    stage = ctx.get_stage()
    keys = og.Controller.Keys
    nodes = [
        ("Tick", "omni.graph.action.OnTick"),
        ("Position", "omni.graph.nodes.ReadPrimLocalTransform"),
        ("Translation", "omni.graph.nodes.GetMatrix4Translation"),
        ("Axis", "omni.graph.nodes.BreakVector3"),
        ("PressLimit", "omni.graph.nodes.ConstantDouble"),
        ("ReleaseLimit", "omni.graph.nodes.ConstantDouble"),
        ("Pressed", "omni.graph.nodes.Compare"),
        ("Released", "omni.graph.nodes.Compare"),
        ("OnPress", "omni.graph.action.Branch"),
        ("OnRelease", "omni.graph.action.Branch"),
        ("Edge", "omni.graph.action.Once"),
        ("State", "omni.graph.nodes.ReadPrimAttribute"),
        ("ToBool", "omni.graph.nodes.ToBool"),
        ("Toggle", "omni.graph.action.Branch"),
    ]
    target = lambda path: [usdrt.Sdf.Path(path)]
    values = [
        ("Tick.inputs:onlyPlayback", True),
        ("Position.inputs:prim", target(button_path)),
        ("PressLimit.inputs:value", x0 - PRESSED_MM * 0.001),
        ("ReleaseLimit.inputs:value", x0 - RELEASED_MM * 0.001),
        ("Pressed.inputs:operation", "<="),
        ("Released.inputs:operation", ">="),
        ("State.inputs:name", "factory:lampOn"),
        ("State.inputs:prim", target(SIGNAL)),
    ]
    links = [
        ("Position.outputs:value", "Translation.inputs:matrix"),
        ("Translation.outputs:translation", "Axis.inputs:tuple"),
        ("Axis.outputs:x", "Pressed.inputs:a"),
        ("Axis.outputs:x", "Released.inputs:a"),
        ("PressLimit.inputs:value", "Pressed.inputs:b"),
        ("ReleaseLimit.inputs:value", "Released.inputs:b"),
        ("Pressed.outputs:result", "OnPress.inputs:condition"),
        ("Released.outputs:result", "OnRelease.inputs:condition"),
        ("Tick.outputs:tick", "OnPress.inputs:execIn"),
        ("OnPress.outputs:execTrue", "Edge.inputs:execIn"),
        ("OnPress.outputs:execFalse", "OnRelease.inputs:execIn"),
        ("OnRelease.outputs:execTrue", "Edge.inputs:reset"),
        ("State.outputs:value", "ToBool.inputs:value"),
        ("ToBool.outputs:converted", "Toggle.inputs:condition"),
        ("Edge.outputs:once", "Toggle.inputs:execIn"),
    ]
    # 状态标志最后写；灯光和材质使用选定灯独有的属性，不影响同色邻灯。
    for on, branch in ((True, "execFalse"), (False, "execTrue")):
        prefix = "On" if on else "Off"
        operations = [
            ("Lens", SURFACE, "inputs:emissiveColor", "Color3f", ON_COLOR if on else (0.0, 0.0, 0.0))
        ]
        operations.extend(
            (n, emitter(n), "inputs:intensity", "Float", ON_INTENSITY if on else 0.0) for n in targets
        )
        operations.append(("State", SIGNAL, "factory:lampOn", "Bool", on))
        previous = "Toggle.outputs:" + branch
        for suffix, prim, attr, kind, value in operations:
            write = prefix + suffix
            constant = write + "Value"
            nodes.extend(
                [
                    (constant, "omni.graph.nodes.Constant" + kind),
                    (write, "omni.graph.nodes.WritePrimAttribute"),
                ]
            )
            values.extend(
                [
                    (constant + ".inputs:value", value),
                    (write + ".inputs:prim", target(prim)),
                    (write + ".inputs:name", attr),
                    (write + ".inputs:layerIdentifier", "<Session Layer>"),
                ]
            )
            links.extend(
                [
                    (previous, write + ".inputs:execIn"),
                    (constant + ".inputs:value", write + ".inputs:value"),
                ]
            )
            previous = write + ".outputs:execOut"
    og.Controller.edit(
        {"graph_path": GRAPH, "evaluator_name": "execution"},
        {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: links},
    )
    stage.GetRootLayer().Save()
    meta = json.loads((folder / "scene.json").read_text())
    meta.update(
        scene=name,
        scene_sha256=digest(file),
        geometry_layer="factory.usda",
        geometry_sha256=digest(folder / "factory.usda"),
        indicator={
            "button": BUTTON,
            "outputs": list(targets),
            "mode": "toggle_on_physical_press",
            "pressed_mm": PRESSED_MM,
            "release_mm": RELEASED_MM,
            "initial": "off",
            "source": "用户指定的仿真联动",
        },
    )
    atomic_json(folder / "scene.json", meta)
    return stage


class Indicator:
    """手动步进评测时读取同一物理行程；普通 Play 使用 USD 内置图。"""

    def __init__(self, stage, cabinet="/World/PowerCabinet"):
        self.stage = stage
        self.cabinet = cabinet
        self.signal = cabinet + "/EvaluationSignal"
        self.surface = self.signal + "/Lens/Surface"
        self.info = stage.GetPrimAtPath(self.signal)
        self.targets = list(self.info.GetAttribute("factory:lampOutputs").Get())
        self.armed = True
        self.events = []

    def read(self):
        import numpy as np
        from pxr import UsdShade

        shader = UsdShade.Shader.Get(self.stage, self.surface)
        color = list(shader.GetInput("emissiveColor").Get())
        on = bool(max(color) > 0)
        lamps = {}
        for key in self.targets:
            body = f"{self.cabinet}/{key}_Base/{key}"
            mesh = self.stage.GetPrimAtPath(f"{body}/{key}")
            material = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0]
            intensity = self.stage.GetPrimAtPath(body + "/EvaluationLight").GetAttribute("inputs:intensity").Get()
            if str(material.GetPath()) != self.signal + "/Lens" or (intensity > 0) != on:
                raise RuntimeError("灯面材质与灯光强度不一致 " + key)
            lamps[key] = {"on": on, "emissive_rgb": color, "light_intensity": float(intensity)}
        if self.info.GetAttribute("factory:lampOn").Get() != on or not np.isfinite(color).all():
            raise RuntimeError("灯光回读与保持状态不一致")
        return {"button": BUTTON, "on": on, "outputs": lamps}

    def update(self, stroke_mm, seconds):
        if stroke_mm <= RELEASED_MM:
            self.armed = True
        if stroke_mm < PRESSED_MM or not self.armed:
            return
        self.armed = False
        on = not self.read()["on"]
        self.set_light(on)
        self.events.append({"time_s": seconds, "stroke_mm": stroke_mm, **self.read()})

    def set_light(self, on):
        from pxr import Gf, Usd

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.stage.GetPrimAtPath(self.surface).GetAttribute("inputs:emissiveColor").Set(
                Gf.Vec3f(*(ON_COLOR if on else (0.0, 0.0, 0.0)))
            )
            for key in self.targets:
                light = f"{self.cabinet}/{key}_Base/{key}/EvaluationLight"
                self.stage.GetPrimAtPath(light).GetAttribute("inputs:intensity").Set(
                    ON_INTENSITY if on else 0.0
                )
            self.info.GetAttribute("factory:lampOn").Set(on)
